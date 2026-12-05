using System.Collections.Generic;
using System.Text.Json;
using System.Windows;
using System.Windows.Controls;

namespace MeridianATC.Desktop.Pages;

/// <summary>Live checklists book viewer and challenge/response controls.</summary>
public partial class ChecklistsPage : Page
{
    private sealed record ChecklistEntry(string Name, string Label);
    private JsonElement? _lastSnapshot;

    public ChecklistsPage()
    {
        InitializeComponent();
        Loaded += async (_, _) => await RefreshAsync();
    }

    private async Task RefreshAsync()
    {
        var prevSelected = (ChecklistList.SelectedItem as ChecklistEntry)?.Name;
        var res = await App.Engine.GetAsync("/api/checklists");
        if (res is null)
        {
            Status.Text = "Engine unreachable";
            return;
        }
        _lastSnapshot = res;
        RenderSnapshot(res.Value, prevSelected);
    }

    private void RenderSnapshot(JsonElement snap, string? preferredName)
    {
        var cls = snap.TryGetProperty("aircraft_class", out var pCls) ? pCls.GetString() : "";
        var code = snap.TryGetProperty("type_code", out var pCode) ? pCode.GetString() : "";
        var title = snap.TryGetProperty("title", out var pTitle) ? pTitle.GetString() : "";
        var sim = snap.TryGetProperty("simulator", out var pSim) ? pSim.GetString() : "";
        AircraftHeader.Text = string.IsNullOrWhiteSpace(title) && string.IsNullOrWhiteSpace(code)
            ? $"Class: {cls}"
            : $"{code} — {title} ({cls}, {sim})".Trim();

        if (snap.TryGetProperty("active", out var active) && active.ValueKind == JsonValueKind.Object)
        {
            var aTitle = active.TryGetProperty("title", out var at) ? at.GetString() : "";
            var chal = active.TryGetProperty("challenge", out var ac) ? ac.GetString() : "";
            var resp = active.TryGetProperty("response", out var ar) ? ar.GetString() : "";
            var state = active.TryGetProperty("state", out var st) ? st.GetString() : "";
            ActiveSummary.Text = $"Running {aTitle} [{state}]: {chal} -> {resp}";
        }
        else
        {
            ActiveSummary.Text = "Idle — select a checklist card to run.";
        }

        ChecklistList.DisplayMemberPath = nameof(ChecklistEntry.Label);
        ChecklistList.Items.Clear();

        string? selectedName = preferredName;
        if (snap.TryGetProperty("checklists", out var cards) && cards.ValueKind == JsonValueKind.Array)
        {
            foreach (var card in cards.EnumerateArray())
            {
                var name = card.TryGetProperty("name", out var n) ? n.GetString() ?? "" : "";
                var cTitle = card.TryGetProperty("title", out var ct) ? ct.GetString() ?? name : name;
                var done = card.TryGetProperty("done", out var d) && d.ValueKind == JsonValueKind.True;
                var isAct = card.TryGetProperty("active", out var a) && a.ValueKind == JsonValueKind.True;
                var badge = isAct ? " [ACTIVE]" : done ? " [DONE]" : "";
                var entry = new ChecklistEntry(name, $"{cTitle}{badge}");
                ChecklistList.Items.Add(entry);
                if (selectedName is null && isAct)
                    selectedName = name;
            }
        }

        if (ChecklistList.Items.Count == 0)
        {
            Status.Text = "No checklist cards loaded yet";
            ItemList.Items.Clear();
            return;
        }

        foreach (var obj in ChecklistList.Items)
        {
            if (obj is ChecklistEntry entry && entry.Name == selectedName)
            {
                ChecklistList.SelectedItem = obj;
                break;
            }
        }
        if (ChecklistList.SelectedItem is null)
            ChecklistList.SelectedIndex = 0;

        RenderSelectedItems();
    }

    private void RenderSelectedItems()
    {
        ItemList.Items.Clear();
        if (_lastSnapshot is null || ChecklistList.SelectedItem is not ChecklistEntry selected)
            return;
        if (!_lastSnapshot.Value.TryGetProperty("checklists", out var cards) || cards.ValueKind != JsonValueKind.Array)
            return;
        foreach (var card in cards.EnumerateArray())
        {
            var name = card.TryGetProperty("name", out var n) ? n.GetString() ?? "" : "";
            if (name != selected.Name) continue;
            SelectedCardHeader.Text = card.TryGetProperty("title", out var ct) ? ct.GetString() ?? name : name;
            if (card.TryGetProperty("items", out var items) && items.ValueKind == JsonValueKind.Array)
            {
                foreach (var item in items.EnumerateArray())
                {
                    var chal = item.TryGetProperty("challenge", out var c) ? c.GetString() : "";
                    var resp = item.TryGetProperty("response", out var r) ? r.GetString() : "";
                    string tag = "[MANUAL]";
                    if (item.TryGetProperty("verified", out var v))
                    {
                        if (v.ValueKind == JsonValueKind.True) tag = "[OK]";
                        else if (v.ValueKind == JsonValueKind.False) tag = "[OPEN]";
                    }
                    ItemList.Items.Add($"{tag} {chal} — {resp}");
                }
            }
            break;
        }
    }

    private void ChecklistList_SelectionChanged(object s, SelectionChangedEventArgs e)
        => RenderSelectedItems();

    private async void Run_Click(object s, RoutedEventArgs e)
    {
        if (ChecklistList.SelectedItem is not ChecklistEntry entry) return;
        var r = await App.Engine.PostAsync("/api/checklist", new { name = entry.Name });
        if (r is { } res && res.TryGetProperty("state", out var st))
        {
            _lastSnapshot = st;
            RenderSnapshot(st, entry.Name);
        }
        Status.Text = r is { } okRes && okRes.TryGetProperty("ok", out var ok) && ok.GetBoolean()
            ? $"Running {entry.Name}" : $"Could not run {entry.Name}";
    }

    private async Task SendActionAsync(string action)
    {
        var prev = (ChecklistList.SelectedItem as ChecklistEntry)?.Name;
        var r = await App.Engine.PostAsync("/api/checklist/action", new { action });
        if (r is { } res && res.TryGetProperty("state", out var st))
        {
            _lastSnapshot = st;
            RenderSnapshot(st, prev);
        }
        Status.Text = r is { } okRes && okRes.TryGetProperty("ok", out var ok) && ok.GetBoolean()
            ? $"Checklist action: {action}" : $"Action {action} did not apply";
    }

    private async void Confirm_Click(object s, RoutedEventArgs e) => await SendActionAsync("confirm");
    private async void Skip_Click(object s, RoutedEventArgs e) => await SendActionAsync("skip");
    private async void Stop_Click(object s, RoutedEventArgs e) => await SendActionAsync("stop");
    private async void Reset_Click(object s, RoutedEventArgs e) => await SendActionAsync("reset");
    private async void Refresh_Click(object s, RoutedEventArgs e) => await RefreshAsync();
}
