using System.Text.Json;
using System.Windows;
using System.Windows.Controls;

namespace MeridianATC.Desktop.Pages;

/// <summary>Flight monitor: the state snapshot and the traffic strips.</summary>
public partial class FlightMonitorPage : Page
{
    public FlightMonitorPage()
    {
        InitializeComponent();
        Loaded += async (_, _) => await RefreshAsync();
    }

    private void Row(StackPanel where, string label, string value)
    {
        where.Children.Add(new TextBlock
        {
            Text = label, Foreground =
                new System.Windows.Media.SolidColorBrush(
                    System.Windows.Media.Color.FromRgb(0x8A, 0x95, 0xA5)),
        });
        where.Children.Add(new TextBlock
        {
            Text = value, FontSize = 15, FontWeight = FontWeights.SemiBold,
            Margin = new Thickness(0, 0, 0, 10),
        });
    }

    private async Task RefreshAsync()
    {
        Left.Children.Clear(); Middle.Children.Clear(); Right.Children.Clear();
        Traffic.Items.Clear();
        Autonomy.Children.Clear();
        var s = await App.Engine.GetAsync("/api/state");
        if (s is not { } st) { Row(Left, "Engine", "no answer"); return; }

        if (st.ValueKind == JsonValueKind.Object
            && st.TryGetProperty("aircraft", out var a))
        {
            Row(Left, "Callsign", JsonFields.Text(a, "callsign"));
            Row(Left, "Type", JsonFields.Text(a, "type"));
            Row(Left, "Wake", JsonFields.Text(a, "wake"));
        }
        if (st.ValueKind == JsonValueKind.Object
            && st.TryGetProperty("position", out var p))
        {
            Row(Middle, "Altitude", $"{JsonFields.Text(p, "altitude_ft")} ft");
            Row(Middle, "Heading", $"{JsonFields.Text(p, "heading")}°");
            Row(Middle, "Ground speed", $"{JsonFields.Text(p, "ground_speed_kt")} kt");
            Row(Middle, "On ground", JsonFields.Text(p, "on_ground"));
            Row(Middle, "Squawk", JsonFields.Text(p, "squawk"));
        }
        if (st.ValueKind == JsonValueKind.Object
            && st.TryGetProperty("flight", out var f))
        {
            Row(Right, "Phase", JsonFields.Text(f, "phase"));
            Row(Right, "Departure", JsonFields.Text(f, "departure"));
            Row(Right, "Destination", JsonFields.Text(f, "destination"));
            Row(Right, "Rules", JsonFields.Text(f, "rules"));
            Row(Right, "Runway", JsonFields.Text(f, "runway"));
        }
        if (st.ValueKind == JsonValueKind.Object
            && st.TryGetProperty("traffic", out var t) &&
            t.ValueKind == JsonValueKind.Array)
            foreach (var strip in t.EnumerateArray())
                Traffic.Items.Add(
                    strip.ValueKind == JsonValueKind.String
                        ? strip.GetString() ?? ""
                        : strip.ToString());

        // First Officer state, kept to the documented status fields so a
        // limited or older engine still draws a readable row.
        if (JsonFields.Object(st, "autonomous") is { } fo)
        {
            AddChip(Autonomy, JsonFields.Bool(fo, "enabled") ? "FO flying" : "FO off");
            if (!JsonFields.Bool(fo, "available"))
                AddChip(Autonomy, "FO unavailable");
            var mode = JsonFields.Str(fo, "flight_mode");
            if (mode.Length > 0) AddChip(Autonomy, mode);
            if (JsonFields.Bool(fo, "helicopter"))
                AddChip(Autonomy, "rotorcraft");
            var phase = JsonFields.Str(fo, "phase");
            var sub = JsonFields.Str(fo, "sub");
            if (phase.Length > 0)
                AddChip(Autonomy, sub.Length > 0 ? $"{phase} / {sub}" : phase);
            if (phase == "pushback")
            {
                var direction = JsonFields.Str(fo, "pushback_direction");
                var heading = JsonFields.Number(fo, "pushback_target_heading");
                if (direction.Length > 0)
                    AddChip(Autonomy, heading >= 0
                        ? $"pushback {direction} {heading:0}°"
                        : $"pushback {direction}");
            }
            var error = JsonFields.Str(fo, "error");
            var disabled = JsonFields.Str(fo, "disabled_reason");
            if (error.Length > 0) AddChip(Autonomy, $"error: {error}");
            if (disabled.Length > 0) AddChip(Autonomy, $"disabled: {disabled}");
        }
        else
        {
            AddChip(Autonomy, "no First Officer status");
        }
        if (st.ValueKind == JsonValueKind.Object
            && st.TryGetProperty("checklists", out var cl) &&
            cl.ValueKind == JsonValueKind.Array)
            AddChip(Autonomy, $"{cl.GetArrayLength()} checklist cards");
        var book = await App.Engine.GetAsync("/api/checklists");
        if (book is { } clSnap && JsonFields.Object(clSnap, "active") is { } active)
        {
            var aTitle = JsonFields.Str(active, "title");
            var aState = JsonFields.Str(active, "state");
            var index = JsonFields.Int(active, "index");
            var total = JsonFields.Int(active, "total");
            AddChip(Autonomy, $"checklist {aTitle}: {aState} {index}/{total}");
        }

        // The surface advisor: where the aeroplane is on the taxi graph,
        // and what of the issued route is still ahead of it.
        Surface.Children.Clear();
        var surface = await App.Engine.GetAsync("/api/surface");
        if (surface is { } su && JsonFields.Bool(su, "found"))
        {
            Chip($"stand {JsonFields.Text(su, "stand")}", su, "stand");
            Chip($"taxiway {JsonFields.Text(su, "taxiway")}", su, "taxiway");
            if (su.TryGetProperty("next_taxiway", out _))
                Chip($"next: {JsonFields.Text(su, "next_taxiway")}", su, "next_taxiway");
            if (su.TryGetProperty("remaining_m", out _))
                Chip($"{JsonFields.Number(su, "remaining_m"):0} m to the limit", su, "remaining_m");
            if (su.TryGetProperty("clearance_limit", out _))
                Chip($"limit: {JsonFields.Text(su, "clearance_limit")}", su,
                     "clearance_limit");
        }
        else
        {
            Surface.Children.Add(new TextBlock
            {
                Text = "not on an airport the simulator has described",
                Foreground = new System.Windows.Media.SolidColorBrush(
                    System.Windows.Media.Color.FromRgb(0x8A, 0x95, 0xA5)),
            });
        }
    }

    private void Chip(string text, JsonElement root, string prop)
    {
        if (JsonFields.Text(root, prop).Length == 0)
            return;
        AddChip(Surface, text);
    }

    private void AddChip(WrapPanel where, string text)
    {
        where.Children.Add(new Border
        {
            Background = new System.Windows.Media.SolidColorBrush(
                System.Windows.Media.Color.FromRgb(0x1B, 0x22, 0x2D)),
            CornerRadius = new CornerRadius(10),
            Padding = new Thickness(10, 4, 10, 4),
            Margin = new Thickness(0, 0, 8, 4),
            Child = new TextBlock { Text = text, Foreground =
                new System.Windows.Media.SolidColorBrush(
                    System.Windows.Media.Color.FromRgb(0xDD, 0xE5, 0xEE)) },
        });
    }

    private async void Refresh_Click(object s, RoutedEventArgs e)
        => await RefreshAsync();
}
