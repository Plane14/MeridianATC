using System.Diagnostics;
using System.IO;
using System.Net.Http;
using System.Net.Http.Json;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json;

namespace MeridianATC.Desktop;

/// <summary>
/// Launches or attaches to the MeridianATC engine and speaks its local API.
/// </summary>
/// <remarks>
/// The engine is authoritative: every flight fact, clearance, and state the
/// shell shows comes from GET endpoints or the event socket. The shell never
/// computes aviation facts itself.
/// </remarks>
public sealed class EngineClient : IDisposable
{
    /// <summary>The default loopback port the engine's FastAPI server listens on.</summary>
    public const int Port = 8787;

    /// <summary>The configured engine port (env var ``MERIDIANATC_PORT`` or default).</summary>
    public int ActivePort { get; }

    private readonly HttpClient Http;

    public EngineClient() : this(ResolvePort()) { }

    public EngineClient(int port)
    {
        ActivePort = port > 0 && port <= 65535 ? port : Port;
        Http = new HttpClient
        {
            BaseAddress = new Uri($"http://127.0.0.1:{ActivePort}"),
            Timeout = TimeSpan.FromSeconds(10),
        };
    }

    public static int ResolvePort()
    {
        var env = Environment.GetEnvironmentVariable("MERIDIANATC_PORT");
        if (int.TryParse(env, out var parsed) && parsed >= 1 && parsed <= 65535)
            return parsed;
        try
        {
            var cfg = Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "MeridianATC", "config.yaml");
            if (File.Exists(cfg))
            {
                var inToolbar = false;
                foreach (var raw in File.ReadAllLines(cfg))
                {
                    var trimmed = raw.Trim();
                    if (string.IsNullOrEmpty(trimmed) || trimmed.StartsWith("#")) continue;
                    if (!raw.StartsWith(" ") && !raw.StartsWith("\t") && trimmed.EndsWith(":"))
                        inToolbar = trimmed == "toolbar:";
                    else if (inToolbar && trimmed.StartsWith("port:"))
                    {
                        var val = trimmed.Substring(5).Split('#')[0].Trim();
                        if (int.TryParse(val, out var yamlPort) && yamlPort >= 1 && yamlPort <= 65535)
                            return yamlPort;
                    }
                }
            }
        }
        catch (IOException) { }
        return Port;
    }

    private Process? _engine;
    private ClientWebSocket? _socket;
    private CancellationTokenSource? _listen;
    private readonly SemaphoreSlim _connectGate = new(1, 1);
    private bool _disposed;

    /// <summary>Raised for every event the engine publishes on the socket.</summary>
    public event Action<JsonElement>? OnEvent;

    /// <summary>True once the engine answered a ping.</summary>
    public bool Connected { get; private set; }

    /// <summary>Start or attach to the engine, then begin the event stream.</summary>
    public async Task<bool> ConnectAsync(CancellationToken ct = default)
    {
        await _connectGate.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            // A second call while connected must not start a second ListenAsync:
            // two loops would fight over _socket and Connected.
            if (Connected) return true;
            if (await PingAsync(ct))
            {
                Connected = true;
                // OnlyOnFaulted: a faulted fire-and-forget task is observed here
                // rather than surfacing on UnobservedTaskException.
                _ = ListenAsync().ContinueWith(t => _ = t.Exception,
                    TaskContinuationOptions.OnlyOnFaulted);
                return true;
            }
            if (await TryLaunchAsync(ct) && await PingAsync(ct, retries: 40,
                    delay: TimeSpan.FromMilliseconds(500)))
            {
                Connected = true;
                _ = ListenAsync().ContinueWith(t => _ = t.Exception,
                    TaskContinuationOptions.OnlyOnFaulted);
                return true;
            }
            Connected = false;
            return false;
        }
        finally
        {
            _connectGate.Release();
        }
    }

    private async Task<bool> PingAsync(CancellationToken ct, int retries = 1,
        TimeSpan? delay = null)
    {
        for (var i = 0; i < retries && !ct.IsCancellationRequested; i++)
        {
            try
            {
                var r = await Http.GetAsync("/api/state", ct);
                if (r.IsSuccessStatusCode) return true;
            }
            catch (HttpRequestException) { }
            catch (TaskCanceledException) { }
            if (delay is { } d && i + 1 < retries)
            {
                try { await Task.Delay(d, ct); }
                catch (OperationCanceledException) { return false; }
            }
        }
        return false;
    }

    private async Task<bool> TryLaunchAsync(CancellationToken ct)
    {
        if (ct.IsCancellationRequested) return false;
        // The bundled engine beside the shell, then the development tree.
        var path = FindEngine(AppContext.BaseDirectory, Environment.ProcessPath);
        if (path is null) return false;
        try
        {
            _engine = Process.Start(new ProcessStartInfo(path,
                "gui --no-browser")
            {
                UseShellExecute = false,
                CreateNoWindow = true,
            });
            return _engine is not null;
        }
        catch (Exception)
        {
            return false;
        }
    }

    public static string? FindEngine(string directory, string? processPath)
    {
        var candidates = new[]
        {
            Path.Combine(directory, "engine", "meridianatc.exe"),
            Path.Combine(directory, "MeridianATC.exe"),
        };
        return candidates.FirstOrDefault(p => File.Exists(p) &&
            !string.Equals(Path.GetFullPath(p), processPath,
                StringComparison.OrdinalIgnoreCase));
    }

    public static string SimulatorName(JsonElement state)
    {
        var source = JsonFields.Str(state, "source");
        var name = source switch
        {
            "xplane" => "X-Plane 12",
            "simconnect" => "Microsoft Flight Simulator",
            _ => "Manual / replay",
        };
        return JsonFields.Bool(state, "connected")
            ? name : name + " (disconnected)";
    }

    public static JsonElement? StateFromEvent(JsonElement envelope)
    {
        var kind = JsonFields.Str(envelope, "kind");
        return (kind == "state" || kind == "snapshot")
            && envelope.ValueKind == JsonValueKind.Object
            && envelope.TryGetProperty("state", out var state)
            ? state.Clone() : null;
    }

    /// <summary>GET an endpoint and read its JSON body.</summary>
    public async Task<JsonElement?> GetAsync(string path,
        CancellationToken ct = default)
    {
        try
        {
            using var r = await Http.GetAsync(path, ct);
            if (!r.IsSuccessStatusCode) return null;
            var text = await r.Content.ReadAsStringAsync(ct);
            using var doc = JsonDocument.Parse(text);
            return doc.RootElement.Clone();
        }
        catch (Exception) { return null; }
    }

    /// <summary>POST a JSON body and read the answer.</summary>
    public async Task<JsonElement?> PostAsync(string path, object body,
        CancellationToken ct = default)
    {
        try
        {
            using var r = await Http.PostAsJsonAsync(path, body, ct);
            if (!r.IsSuccessStatusCode) return null;
            var text = await r.Content.ReadAsStringAsync(ct);
            using var doc = JsonDocument.Parse(text);
            return doc.RootElement.Clone();
        }
        catch (Exception) { return null; }
    }

    private async Task ListenAsync()
    {
        _listen?.Cancel();
        _listen = new CancellationTokenSource();
        var token = _listen.Token;
        while (!token.IsCancellationRequested)
        {
            try
            {
                _socket?.Dispose();
                _socket = new ClientWebSocket();
                await _socket.ConnectAsync(
                    new Uri($"ws://127.0.0.1:{ActivePort}/ws"), token);
                Connected = true;
                var buffer = new byte[64 * 1024];
                while (_socket.State == WebSocketState.Open &&
                       !token.IsCancellationRequested)
                {
                    using var message = new MemoryStream();
                    WebSocketReceiveResult chunk;
                    do
                    {
                        chunk = await _socket.ReceiveAsync(buffer, token);
                        if (chunk.MessageType == WebSocketMessageType.Close)
                            break;
                        message.Write(buffer, 0, chunk.Count);
                    } while (!chunk.EndOfMessage);
                    if (chunk.MessageType == WebSocketMessageType.Close) break;
                    try
                    {
                        using var doc = JsonDocument.Parse(
                            message.ToArray());
                        OnEvent?.Invoke(doc.RootElement.Clone());
                    }
                    catch (JsonException) { }
                }
            }
            catch (Exception)
            {
                // Reconnect: the engine may still be starting.
            }
            // The socket died or the engine closed it: until a new one opens
            // the API cannot be relied on, whatever the last ping said.
            Connected = false;
            try { await Task.Delay(2000, token); }
            catch (TaskCanceledException) { break; }
        }
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Connected = false;
        _listen?.Cancel();
        try { _socket?.Dispose(); }
        catch (Exception) { }
        Http.Dispose();
        // The engine belongs to the user: started by us, it may outlive the
        // window the way a co-pilot outlives the briefing. The Process handle
        // is still ours to release though.
        _engine?.Dispose();
    }
}
