using System.Text.Json;
using System.Windows;
using System.Windows.Controls;

namespace MeridianATC.Desktop.Pages;

/// <summary>Dashboard: state summary, the next-call hint, typed radio.</summary>
public partial class DashboardPage : Page
{
    public DashboardPage()
    {
        InitializeComponent();
        Loaded += async (_, _) => await RefreshAsync();
        App.Engine.OnEvent += OnEngineEvent;
        Unloaded += (_, _) => App.Engine.OnEvent -= OnEngineEvent;
    }

    private async Task RefreshAsync()
    {
        var state = await App.Engine.GetAsync("/api/state");
        if (state is { } s)
        {
            ApplySnapshot(s);
        }
        var hint = await App.Engine.GetAsync("/api/guidance");
        if (hint is { } h)
        {
            HintTitle.Text = JsonFields.Text(h, "title");
            HintDetail.Text = JsonFields.Text(h, "detail");
            HintExample.Text = JsonFields.Text(h, "example");
        }
    }

    private void OnEngineEvent(JsonElement e)
    {
        if (EngineClient.StateFromEvent(e) is { } snapshot)
        {
            _ = Dispatcher.BeginInvoke(() => ApplySnapshot(snapshot));
            return;
        }
        // Only "event" envelopes carry a line worth logging; "state" and
        // "setup" payloads would draw a row of nothing every snapshot.
        if (JsonFields.Str(e, "kind") != "event")
            return;
        var type = JsonFields.Str(e, "type");
        var text = JsonFields.Str(e, "text");
        if (string.IsNullOrEmpty(text)) return;
        var speaker = JsonFields.Str(e, "speaker");
        if (string.IsNullOrEmpty(speaker)) speaker = type;
        _ = Dispatcher.BeginInvoke(() =>
        {
            Log.Items.Insert(0, $"{speaker}: {text}");
            if (Log.Items.Count > 100) Log.Items.RemoveAt(100);
        });
    }

    private void ApplySnapshot(JsonElement s)
    {
        Simulator.Text = EngineClient.SimulatorName(s);
        Callsign.Text = OrDash(JsonFields.Text(s, "aircraft", "callsign"));
        Phase.Text = OrDash(JsonFields.Text(s, "flight", "phase"));
        Frequency.Text = OrDash(JsonFields.Text(s, "radio", "com1"));
        AutonomousState.Text = JsonFields.Object(s, "autonomous") is { } fo
            && JsonFields.Bool(fo, "enabled") ? "on" : "off";
    }

    private static string OrDash(string value) =>
        string.IsNullOrEmpty(value) ? "—" : value;

    private async void Send_Click(object sender, RoutedEventArgs e)
    {
        var text = SayBox.Text.Trim();
        if (text.Length == 0) return;
        SayBox.Clear();
        await App.Engine.PostAsync("/api/say", new { text });
    }

    private async void Autonomous_Click(object sender, RoutedEventArgs e)
    {
        var enable = !AutonomousState.Text.Equals("on",
            StringComparison.OrdinalIgnoreCase);
        var r = await App.Engine.PostAsync("/api/autonomous",
            new { enabled = enable });
        if (r is { } res && JsonFields.Object(res, "autonomous") is { } a)
        {
            AutonomousState.Text = JsonFields.Bool(a, "enabled") ? "on" : "off";
        }
        else if (r is null)
        {
            AutonomousState.Text = "offline";
        }
    }
}
