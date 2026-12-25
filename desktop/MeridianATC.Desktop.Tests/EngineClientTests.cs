using System.Net;
using System.Net.Sockets;
using System.Text.Json;
using MeridianATC.Desktop;
using Xunit;

namespace MeridianATC.Desktop.Tests;

/// <summary>
/// The engine client's contract: endpoints parse, events surface, and a
/// dead engine never hangs a screen.
/// </summary>
public sealed class EngineClientTests
{
    [Theory]
    [InlineData("xplane", true, "X-Plane 12")]
    [InlineData("xplane", false, "X-Plane 12 (disconnected)")]
    [InlineData("simconnect", true, "Microsoft Flight Simulator")]
    [InlineData("manual", true, "Manual / replay")]
    public void SimulatorNamesComeFromState(string source, bool connected, string expected)
    {
        using var doc = JsonDocument.Parse(JsonSerializer.Serialize(new { source, connected }));
        Assert.Equal(expected, EngineClient.SimulatorName(doc.RootElement));
    }

    [Fact]
    public void StateEnvelopesUpdateTheDashboardRatherThanBeingIgnored()
    {
        using var message = JsonDocument.Parse("{\"kind\":\"state\",\"state\":{\"source\":\"xplane\",\"connected\":true}}");
        var state = EngineClient.StateFromEvent(message.RootElement);
        Assert.True(state.HasValue);
        Assert.Equal("X-Plane 12", EngineClient.SimulatorName(state.Value));
        using var line = JsonDocument.Parse("{\"kind\":\"event\",\"text\":\"radio\"}");
        Assert.Null(EngineClient.StateFromEvent(line.RootElement));
    }

    [Fact]
    public void MissingEngineDoesNotLaunchTheShellRecursively()
    {
        var directory = Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString());
        Directory.CreateDirectory(directory);
        try
        {
            var shell = Path.Combine(directory, "MeridianATC.exe");
            File.WriteAllText(shell, "shell");
            Assert.Null(EngineClient.FindEngine(directory, shell));
            Directory.CreateDirectory(Path.Combine(directory, "engine"));
            var engine = Path.Combine(directory, "engine", "meridianatc.exe");
            File.WriteAllText(engine, "engine");
            Assert.Equal(engine, EngineClient.FindEngine(directory, shell));
        }
        finally { Directory.Delete(directory, true); }
    }

    [Fact]
    public void PortIsTheEngineOne()
    {
        Assert.Equal(8787, EngineClient.Port);
    }

    [Fact]
    public async Task GetOnNothingReturnsNullRatherThanThrowing()
    {
        // No engine running: the call must come back empty, not fault, so a
        // screen opened before the engine is up does not die with it.
        using var client = ClientOnUnusedPort();
        var result = await client.GetAsync("/api/state",
            new CancellationTokenSource(TimeSpan.FromSeconds(2)).Token);
        Assert.Null(result);
    }

    [Fact]
    public async Task PostOnNothingReturnsNullRatherThanThrowing()
    {
        using var client = ClientOnUnusedPort();
        var result = await client.PostAsync("/api/say", new { text = "hi" },
            new CancellationTokenSource(TimeSpan.FromSeconds(2)).Token);
        Assert.Null(result);
    }

    private static EngineClient ClientOnUnusedPort()
    {
        // Never target the default port: a live engine may be running on
        // 8787 and a canned POST must not reach it.
        using var listener = new TcpListener(IPAddress.Loopback, 0);
        listener.Start();
        var port = ((IPEndPoint)listener.LocalEndpoint).Port;
        listener.Stop();
        return new EngineClient(port);
    }

    [Fact]
    public void JsonFieldsTolerateMissingAndMistypedValues()
    {
        using var doc = JsonDocument.Parse(
            "{\"s\":\"ok\",\"n\":12,\"ns\":\"34\",\"b\":true,\"o\":{\"x\":\"y\"}}");
        var root = doc.RootElement;
        Assert.Equal("ok", JsonFields.Str(root, "s"));
        Assert.Equal("", JsonFields.Str(root, "n"));
        Assert.Equal("", JsonFields.Str(root, "missing"));
        Assert.Equal(12, JsonFields.Int(root, "n"));
        Assert.Equal(34, JsonFields.Int(root, "ns"));
        Assert.Equal(0, JsonFields.Int(root, "s"));
        Assert.Equal(12, JsonFields.Number(root, "n"));
        Assert.True(JsonFields.Bool(root, "b"));
        Assert.False(JsonFields.Bool(root, "s"));
        Assert.False(JsonFields.Bool(root, "missing"));
        Assert.Equal("y", JsonFields.Text(root, "o", "x"));
        Assert.Equal("", JsonFields.Text(root, "o", "missing"));
        Assert.Equal("", JsonFields.Text(root, "s", "deeper"));
        Assert.Null(JsonFields.Object(root, "s"));
    }

    [Fact]
    public void MalformedEnvelopesDoNotThrow()
    {
        using var array = JsonDocument.Parse("[]");
        Assert.Null(EngineClient.StateFromEvent(array.RootElement));
        using var wrongKind = JsonDocument.Parse("{\"kind\":5,\"state\":{}}");
        Assert.Null(EngineClient.StateFromEvent(wrongKind.RootElement));
        Assert.Equal("Manual / replay (disconnected)",
                     EngineClient.SimulatorName(wrongKind.RootElement));
    }

    [Fact]
    public void EventPayloadParses()
    {
        // The shape the engine publishes on the socket, read the way the
        // dashboard reads it.
        using var doc = JsonDocument.Parse(
            "{\"kind\": \"controller\", \"text\": \"cleared to land\"," +
            "\"speaker\": \"Tower\"}");
        Assert.Equal("controller",
                     doc.RootElement.GetProperty("kind").GetString());
        Assert.Equal("cleared to land",
                     doc.RootElement.GetProperty("text").GetString());
    }
}
