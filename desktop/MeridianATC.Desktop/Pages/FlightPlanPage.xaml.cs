using System.Text.Json;
using System.Windows;
using System.Windows.Controls;

namespace MeridianATC.Desktop.Pages;

/// <summary>Flight plan fields, written to the engine, plus SimBrief import.</summary>
public partial class FlightPlanPage : Page
{
    public FlightPlanPage()
    {
        InitializeComponent();
        Loaded += async (_, _) => await RefreshAsync();
    }

    private async Task RefreshAsync()
    {
        var s = await App.Engine.GetAsync("/api/settings");
        if (s is { } data && JsonFields.Object(data, "config") is { } cfg)
        {
            if (JsonFields.Object(cfg, "flight") is { } f)
            {
                Callsign.Text = JsonFields.Text(f, "callsign");
                AircraftType.Text = JsonFields.Text(f, "aircraft_type");
                Departure.Text = JsonFields.Text(f, "departure");
                Destination.Text = JsonFields.Text(f, "destination");
                if (f.TryGetProperty("cruise_altitude_ft", out _))
                    Cruise.Text = JsonFields.Int(f, "cruise_altitude_ft").ToString();
            }
            SimbriefUser.Text = JsonFields.Text(cfg, "simbrief", "username");
        }
    }

    private async void Apply_Click(object s, RoutedEventArgs e)
    {
        var body = new Dictionary<string, object?>
        {
            ["callsign"] = Callsign.Text.Trim(),
            ["aircraft_type"] = AircraftType.Text.Trim(),
            ["departure"] = Departure.Text.Trim(),
            ["destination"] = Destination.Text.Trim(),
        };
        if (int.TryParse(Cruise.Text, out var cruise))
            body["cruise_altitude_ft"] = cruise;
        var r = await App.Engine.PostAsync("/api/flight", body);
        if (r is not { } res)
        {
            Result.Text = "engine unreachable";
            return;
        }
        if (JsonFields.Bool(res, "ok"))
        {
            Result.Text = "applied";
            return;
        }
        var why = JsonFields.Str(res, "error");
        Result.Text = why.Length > 0 ? why : "refused";
    }

    private async void Simbrief_Click(object s, RoutedEventArgs e)
    {
        var r = await App.Engine.PostAsync("/api/simbrief",
            new { username = SimbriefUser.Text.Trim() });
        if (r is not { } res)
            Result.Text = "engine unreachable";
        else if (JsonFields.Bool(res, "ok"))
            Result.Text = "SimBrief plan loaded";
        else
            Result.Text = JsonFields.Str(res, "error") is { Length: > 0 } why
                ? why : "SimBrief import failed";
        await RefreshAsync();
    }
}
