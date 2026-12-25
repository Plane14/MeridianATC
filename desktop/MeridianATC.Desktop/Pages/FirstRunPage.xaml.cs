using System.Text.Json;
using System.Windows;
using System.Windows.Controls;

namespace MeridianATC.Desktop.Pages;

/// <summary>First run: the consent StormATC asked before any cloud use.</summary>
public partial class FirstRunPage : Page
{
    public FirstRunPage()
    {
        InitializeComponent();
        Loaded += async (_, _) =>
        {
            var s = await App.Engine.GetAsync("/api/settings");
            if (s is { } d)
                Consent.IsChecked =
                    JsonFields.Text(d, "config", "network", "cloud_consent") == "yes";
        };
    }

    private async void Continue_Click(object s, RoutedEventArgs e)
    {
        var r = await App.Engine.PostAsync("/api/settings",
            new Dictionary<string, object?>
            { ["network.cloud_consent"] = Consent.IsChecked == true });
        if (r is not { } res)
        {
            Result.Text = "Engine unreachable — nothing was saved.";
            return;
        }
        if (!JsonFields.Bool(res, "ok"))
        {
            var why = JsonFields.Str(res, "error");
            Result.Text = why.Length > 0 ? why : "Could not save consent.";
            return;
        }
        Result.Text = Consent.IsChecked == true
            ? "Consent given — cloud services are available."
            : "No consent — the program runs fully offline.";
    }
}
