using System.Text.Json;
using System.Windows;
using System.Windows.Controls;

namespace MeridianATC.Desktop.Pages;

/// <summary>Settings: the AI/speech/offline/consent cluster, through the API.</summary>
public partial class SettingsPage : Page
{
    public SettingsPage()
    {
        InitializeComponent();
        Loaded += async (_, _) => await RefreshAsync();
    }

    private async Task RefreshAsync()
    {
        var s = await App.Engine.GetAsync("/api/settings");
        if (s is not { } data) return;
        if (JsonFields.Object(data, "config") is { } cfg)
        {
            if (JsonFields.Object(cfg, "ai") is { } ai)
            {
                Select(Provider, JsonFields.Str(ai, "provider"));
                Model.Text = JsonFields.Str(ai, "model");
                Host.Text = JsonFields.Str(ai, "host");
                Phrasing.IsChecked = JsonFields.Bool(ai, "phrasing");
            }
            if (JsonFields.Object(cfg, "speech") is { } sp)
            {
                Select(SttEngine, JsonFields.Str(sp, "stt_engine"));
                DeepgramModel.Text = JsonFields.Str(sp, "deepgram_model");
            }
            if (JsonFields.Object(cfg, "network") is { } net)
            {
                Offline.IsChecked = JsonFields.Bool(net, "offline");
                Consent.IsChecked = JsonFields.Bool(net, "cloud_consent");
            }
        }
    }

    private async void Save_Click(object s, RoutedEventArgs e)
    {
        var changes = new Dictionary<string, object?>
        {
            ["ai.provider"] = (Provider.SelectedItem as ComboBoxItem)
                ?.Content?.ToString(),
            ["ai.model"] = Model.Text.Trim(),
            ["ai.host"] = Host.Text.Trim(),
            ["ai.phrasing"] = Phrasing.IsChecked == true,
            ["speech.stt_engine"] = (SttEngine.SelectedItem as ComboBoxItem)
                ?.Content?.ToString(),
            ["speech.deepgram_model"] = DeepgramModel.Text.Trim(),
            ["network.offline"] = Offline.IsChecked == true,
            ["network.cloud_consent"] = Consent.IsChecked == true,
        };
        // Secrets go only when the pilot typed one: empty keeps what is set.
        if (ApiKey.Password.Length > 0)
            changes["ai.api_key"] = ApiKey.Password;
        if (DeepgramKey.Password.Length > 0)
            changes["speech.deepgram_key"] = DeepgramKey.Password;
        var r = await App.Engine.PostAsync("/api/settings", changes);
        if (r is not { } res)
        {
            Result.Text = "engine unreachable";
            return;
        }
        if (JsonFields.Bool(res, "ok"))
        {
            Result.Text = "saved";
            return;
        }
        var why = JsonFields.Str(res, "error");
        Result.Text = why.Length > 0 ? why : "refused";
    }

    private static void Select(ComboBox box, string value)
    {
        foreach (var item in box.Items)
            if (item is ComboBoxItem c &&
                c.Content?.ToString() == value)
            { box.SelectedItem = item; return; }
    }
}
