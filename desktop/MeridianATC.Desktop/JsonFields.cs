using System.Globalization;
using System.Text.Json;

namespace MeridianATC.Desktop;

/// <summary>
/// Safe reads from engine JSON. The API is authoritative and its shape is
/// known, but a missing field, a number arriving as text, or a stale engine
/// must produce an empty value rather than an exception inside an async UI
/// handler (which would take the window down).
/// </summary>
public static class JsonFields
{
    /// <summary>A string property, or "" when absent or another kind.</summary>
    public static string Str(JsonElement element, string name)
    {
        if (element.ValueKind == JsonValueKind.Object
            && element.TryGetProperty(name, out var value)
            && value.ValueKind == JsonValueKind.String)
            return value.GetString() ?? "";
        return "";
    }

    /// <summary>A scalar property as display text ("yes"/"no" for booleans).</summary>
    public static string Text(JsonElement element, string name)
    {
        if (element.ValueKind != JsonValueKind.Object
            || !element.TryGetProperty(name, out var value))
            return "";
        return Scalar(value);
    }

    /// <summary>A nested property as display text, or "" when any step is missing.</summary>
    public static string Text(JsonElement element, params string[] path)
    {
        var current = element;
        foreach (var name in path)
        {
            if (current.ValueKind != JsonValueKind.Object
                || !current.TryGetProperty(name, out current))
                return "";
        }
        return Scalar(current);
    }

    private static string Scalar(JsonElement value) => value.ValueKind switch
    {
        JsonValueKind.String => value.GetString() ?? "",
        JsonValueKind.Number => value.ToString(),
        JsonValueKind.True => "yes",
        JsonValueKind.False => "no",
        _ => "",
    };

    /// <summary>True only for a JSON true; absent, false, or other kinds are false.</summary>
    public static bool Bool(JsonElement element, string name) =>
        element.ValueKind == JsonValueKind.Object
        && element.TryGetProperty(name, out var value)
        && value.ValueKind == JsonValueKind.True;

    /// <summary>An integer property, accepting a numeric string; 0 when absent.</summary>
    public static int Int(JsonElement element, string name)
    {
        if (element.ValueKind == JsonValueKind.Object
            && element.TryGetProperty(name, out var value))
        {
            if (value.ValueKind == JsonValueKind.Number
                && value.TryGetInt32(out var number))
                return number;
            if (value.ValueKind == JsonValueKind.String
                && int.TryParse(value.GetString(), NumberStyles.Integer,
                    CultureInfo.InvariantCulture, out var parsed))
                return parsed;
        }
        return 0;
    }

    /// <summary>A floating-point property, accepting a numeric string; 0 when absent.</summary>
    public static double Number(JsonElement element, string name)
    {
        if (element.ValueKind == JsonValueKind.Object
            && element.TryGetProperty(name, out var value))
        {
            if (value.ValueKind == JsonValueKind.Number
                && value.TryGetDouble(out var number))
                return number;
            if (value.ValueKind == JsonValueKind.String
                && double.TryParse(value.GetString(), NumberStyles.Float,
                    CultureInfo.InvariantCulture, out var parsed))
                return parsed;
        }
        return 0;
    }

    /// <summary>An object property, or null when absent or another kind.</summary>
    public static JsonElement? Object(JsonElement element, string name)
    {
        if (element.ValueKind == JsonValueKind.Object
            && element.TryGetProperty(name, out var value)
            && value.ValueKind == JsonValueKind.Object)
            return value;
        return null;
    }
}
