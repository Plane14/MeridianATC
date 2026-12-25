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
        var cls = JsonFields.Str(snap, "aircraft_class");
        var code = JsonFields.Str(snap, "type_code");
        var title = JsonFields.Str(snap, "title");
        var sim = JsonFields.Str(snap, "simulator");
        AircraftHeader.Text = string.IsNullOrWhiteSpace(title) && string.IsNullOrWhiteSpace(code)
            ? $"Class: {cls}"
            : $"{code} — {title} ({cls}, {sim})".Trim();
        if (snap.ValueKind == JsonValueKind.Object
            && snap.TryGetProperty("problems", out var problems)
            && problems.ValueKind == JsonValueKind.Array
            && problems.GetArrayLength() > 0)
        {
            var notes = new List<string>();
            foreach (var problem in problems.EnumerateArray())
                notes.Add(problem.ToString());
            Status.Text = $"Checklist book notes: {string.Join("; ", notes)}";
        }

        if (JsonFields.Object(snap, "active") is { } active)
        {
            var aTitle = JsonFields.Str(active, "title");
            var chal = JsonFields.Str(active, "challenge");
            var resp = JsonFields.Str(active, "response");
            var state = JsonFields.Str(active, "state");
            ActiveSummary.Text = $"Running {aTitle} [{state}]: {chal} -> {resp}";
        }
        else
        {
            ActiveSummary.Text = "Idle — select a checklist card to run.";
        }

        ChecklistList.DisplayMemberPath = nameof(ChecklistEntry.Label);
        ChecklistList.Items.Clear();

        string? selectedName = preferredName;
        if (snap.ValueKind == JsonValueKind.Object
            && snap.TryGetProperty("checklists", out var cards)
            && cards.ValueKind == JsonValueKind.Array)
        {
            foreach (var card in cards.EnumerateArray())
            {
                var name = JsonFields.Str(card, "name");
                var cTitle = JsonFields.Str(card, "title");
                if (string.IsNullOrEmpty(cTitle)) cTitle = name;
                var done = JsonFields.Bool(card, "done");
                var isAct = JsonFields.Bool(card, "active");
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
        if (_lastSnapshot.Value.ValueKind != JsonValueKind.Object
            || !_lastSnapshot.Value.TryGetProperty("checklists", out var cards)
            || cards.ValueKind != JsonValueKind.Array)
            return;
        foreach (var card in cards.EnumerateArray())
        {
            var name = JsonFields.Str(card, "name");
            if (name != selected.Name) continue;
            var cTitle = JsonFields.Str(card, "title");
            SelectedCardHeader.Text = string.IsNullOrEmpty(cTitle) ? name : cTitle;
            if (card.TryGetProperty("items", out var items) && items.ValueKind == JsonValueKind.Array)
            {
                foreach (var item in items.EnumerateArray())
                {
                    var chal = JsonFields.Str(item, "challenge");
                    var resp = JsonFields.Str(item, "response");
                    string tag = "[MANUAL]";
                    if (item.ValueKind == JsonValueKind.Object
                        && item.TryGetProperty("verified", out var v))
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
        if (r is { } res && JsonFields.Object(res, "state") is { } st)
        {
            _lastSnapshot = st;
            RenderSnapshot(st, entry.Name);
        }
        var ok = r is { } okRes && JsonFields.Bool(okRes, "ok");
        var why = r is { } errRes ? JsonFields.Str(errRes, "error") : "";
        Status.Text = ok
            ? $"Running {entry.Name}"
            : $"Could not run {entry.Name}"
              + (string.IsNullOrEmpty(why) ? "" : $": {why}");
    }

    private async Task SendActionAsync(string action)
    {
        var prev = (ChecklistList.SelectedItem as ChecklistEntry)?.Name;
        var r = await App.Engine.PostAsync("/api/checklist/action", new { action });
        if (r is { } res && JsonFields.Object(res, "state") is { } st)
        {
            _lastSnapshot = st;
            RenderSnapshot(st, prev);
        }
        var ok = r is { } okRes && JsonFields.Bool(okRes, "ok");
        var why = r is { } errRes ? JsonFields.Str(errRes, "error") : "";
        Status.Text = ok
            ? $"Checklist action: {action}"
            : $"Action {action} did not apply"
              + (string.IsNullOrEmpty(why) ? "" : $": {why}");
    }

    private async void Confirm_Click(object s, RoutedEventArgs e) => await SendActionAsync("confirm");
    private async void Skip_Click(object s, RoutedEventArgs e) => await SendActionAsync("skip");
    private async void Stop_Click(object s, RoutedEventArgs e) => await SendActionAsync("stop");
    private async void Reset_Click(object s, RoutedEventArgs e) => await SendActionAsync("reset");
    private async void Refresh_Click(object s, RoutedEventArgs e) => await RefreshAsync();
}
