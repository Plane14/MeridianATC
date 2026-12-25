using System.Text.Json;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;

namespace MeridianATC.Desktop.Pages;

/// <summary>Radio: tune COM1, set the squawk, pick a station in range.</summary>
public partial class RadioPage : Page
{
    private readonly List<(string Label, double Mhz)> _stations = new();

    public RadioPage()
    {
        InitializeComponent();
        Loaded += async (_, _) => await RefreshAsync();
    }

    private async Task RefreshAsync()
    {
        var data = await App.Engine.GetAsync("/api/frequencies");
        Stations.Items.Clear();
        _stations.Clear();
        if (data is { } d &&
            d.TryGetProperty("stations", out var list) &&
            list.ValueKind == JsonValueKind.Array)
        {
            foreach (var st in list.EnumerateArray())
            {
                var callsign = JsonFields.Text(st, "callsign");
                if (callsign.Length == 0) callsign = "?";
                var mhz = JsonFields.Number(st, "mhz");
                var dist = JsonFields.Number(st, "distance_nm");
                var label = $"{callsign}  {mhz:0.000}  ({dist:F0} NM)";
                _stations.Add((label, mhz));
                Stations.Items.Add(label);
            }
        }
    }

    private async void Tune_Click(object s, RoutedEventArgs e)
        => await TuneAsync(standby: false);
    private async void Standby_Click(object s, RoutedEventArgs e)
        => await TuneAsync(standby: true);

    private async Task TuneAsync(bool standby)
    {
        if (!double.TryParse(FreqBox.Text, out var mhz))
        {
            TuneResult.Text = "Enter a frequency like 118.310";
            return;
        }
        var r = await App.Engine.PostAsync("/api/tune",
            new { mhz, standby });
        if (r is not { } res)
        {
            TuneResult.Text = "engine unreachable";
            return;
        }
        if (!JsonFields.Bool(res, "ok"))
        {
            var why = JsonFields.Str(res, "error");
            TuneResult.Text = why.Length > 0 ? why : "tune refused";
            return;
        }
        var station = JsonFields.Str(res, "station");
        TuneResult.Text = $"tuned {mhz:0.000}"
            + (station.Length > 0 ? $" — {station}" : "");
    }

    private async void Swap_Click(object s, RoutedEventArgs e)
    {
        var r = await App.Engine.PostAsync("/api/swap", new { radio = 1 });
        TuneResult.Text = r is { } res && JsonFields.Bool(res, "ok")
            ? "radios swapped"
            : "swap refused";
    }

    private async void Squawk_Click(object s, RoutedEventArgs e)
    {
        var code = SquawkBox.Text.Trim();
        var r = await App.Engine.PostAsync("/api/squawk", new { code });
        if (r is { } res && JsonFields.Bool(res, "ok"))
            TuneResult.Text = $"squawk {code}";
        else if (r is { } bad && JsonFields.Str(bad, "error") is { Length: > 0 } why)
            TuneResult.Text = why;
        else
            TuneResult.Text = "squawk refused";
    }

    private async void Stations_DoubleClick(object s, MouseButtonEventArgs e)
    {
        if (Stations.SelectedIndex < 0 ||
            Stations.SelectedIndex >= _stations.Count) return;
        FreqBox.Text = _stations[Stations.SelectedIndex].Mhz.ToString("0.000");
        await TuneAsync(standby: false);
    }
}
