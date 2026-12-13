using System;
using System.Collections.Generic;
using UnityEngine;

// The data of a spec-driven scenario (ADR-019), exactly the JSON that
// ros1/warehouse_eval/src/warehouse_eval/scenario_spec.py writes to Assets/StreamingAssets/scenarios.json.
// Field names are the JSON names, because JsonUtility maps them one to one. Lengths are ROS metres.

[Serializable]
public class NpcWaypoint
{
    public float x;
    public float y;
    /// <summary>Seconds to wait here after arriving; -1 = for ever.</summary>
    public float dwell_s;
}

[Serializable]
public class NpcWorkerSpec
{
    public string name;
    public float speed_mps;
    public float radius_m;
    /// <summary>"once" (holds the last waypoint) or "pingpong".</summary>
    public string mode;
    /// <summary>"robot_departs", "reset" or "robot_within" (ADR-066).</summary>
    public string start_trigger;
    public float start_delay_s;
    public float start_jitter_s;
    /// <summary>robot_within (ADR-066): the worker stands at its first waypoint from the reset and walks once the robot's
    /// centre is within trigger_m (± trigger_jitter_m by the seed) of it; both 0 for the other triggers.</summary>
    public float trigger_m;
    public float trigger_jitter_m;
    /// <summary>robot_passes (ADR-066 amendment 1): the worker walks once the robot's centre has crossed the line normal
    /// to the route at (trigger_x, trigger_y), route direction (trigger_dx, trigger_dy), moved ± trigger_jitter_m.</summary>
    public float trigger_x;
    public float trigger_y;
    public float trigger_dx;
    public float trigger_dy;
    public List<NpcWaypoint> waypoints;
}

[Serializable]
public class ScenarioEntry
{
    public string id;
    public string name;
    public List<NpcWorkerSpec> workers;
}

[Serializable]
public class ScenarioFile
{
    public int schema;
    public List<ScenarioEntry> scenarios;

    public const int SupportedSchema = 1;

    /// <summary>Parses scenarios.json. Throws FormatException when the text is not a supported scenario file.</summary>
    public static ScenarioFile FromJson(string json)
    {
        ScenarioFile file = null;
        try { file = JsonUtility.FromJson<ScenarioFile>(json); }
        catch (ArgumentException ex) { throw new FormatException("scenarios.json is not valid JSON: " + ex.Message); }
        if (file == null) throw new FormatException("scenarios.json has no scenarios");
        if (file.schema != SupportedSchema) throw new FormatException("scenarios.json schema " + file.schema + " is not supported");
        // JsonUtility leaves a missing list as an empty list, not null, so an empty list counts as "no scenarios".
        if (file.scenarios == null || file.scenarios.Count == 0) throw new FormatException("scenarios.json has no scenarios");
        return file;
    }

    /// <summary>The scenario with this id (case does not matter), or null.</summary>
    public ScenarioEntry Find(string id)
    {
        if (scenarios == null || id == null) return null;
        foreach (ScenarioEntry entry in scenarios)
        {
            if (string.Equals(entry.id, id, StringComparison.OrdinalIgnoreCase)) return entry;
        }
        return null;
    }
}

/// <summary>
/// The /sim/reset_scenario text: "ID" (the old protocol), "ID?seed=N", then up to two options in any order, each at most
/// once: "box=on|off" (ADR-023: the draggable red box stays in the scene, back at its start position; off by default) and
/// "mix=realistic|stress|blind" (ADR-065: the workers' classes are drawn from the seed; without it every worker walks its
/// script, as before). Same rules as scenario_spec.parse_reset_options in Python.
/// </summary>
public static class ResetRequest
{
    /// <summary>Without the options: "box" and "mix" are read and ignored. Kept for the callers that predate ADR-023.</summary>
    public static bool TryParse(string text, out string id, out bool hasSeed, out int seed, out string error)
    {
        bool boxOn;
        string mix;
        return TryParse(text, out id, out hasSeed, out seed, out boxOn, out mix, out error);
    }

    /// <summary>Without the mix: "mix" is read and ignored. Kept for the callers that predate ADR-065.</summary>
    public static bool TryParse(string text, out string id, out bool hasSeed, out int seed, out bool boxOn, out string error)
    {
        string mix;
        return TryParse(text, out id, out hasSeed, out seed, out boxOn, out mix, out error);
    }

    /// <summary>
    /// False only for a malformed message (<paramref name="error"/> says why). <paramref name="hasSeed"/> is false for a
    /// plain ID, which must take the old code path. <paramref name="boxOn"/> is true only for "box=on".
    /// <paramref name="mix"/> is null without a mix option.
    /// </summary>
    public static bool TryParse(string text, out string id, out bool hasSeed, out int seed, out bool boxOn, out string mix,
                                out string error)
    {
        id = (text ?? string.Empty).Trim();
        hasSeed = false;
        seed = 0;
        boxOn = false;
        mix = null;
        error = null;
        int q = id.IndexOf('?');
        if (q < 0) return true;

        string query = id.Substring(q + 1);
        id = id.Substring(0, q).Trim();
        const string prefix = "seed=";
        string[] parts = query.Split('&');
        if (id.Length == 0 || parts.Length > 3 || !parts[0].StartsWith(prefix, StringComparison.Ordinal))
        {
            error = "reset message must be ID or ID?seed=N, optionally with &box=on and &mix=realistic|stress|blind";
            return false;
        }
        string digits = parts[0].Substring(prefix.Length);
        if (digits.Length == 0 || digits.Length > 9 || !AllDigits(digits))
        {
            error = "seed must be a non-negative integer";
            return false;
        }
        bool seenBox = false, seenMix = false;
        for (int k = 1; k < parts.Length; k++)
        {
            string opt = parts[k];
            if (!seenBox && (opt == "box=on" || opt == "box=off"))
            {
                seenBox = true;
                boxOn = opt == "box=on";
            }
            else if (!seenMix && opt.StartsWith("mix=", StringComparison.Ordinal) && ReactiveWorker.IsMix(opt.Substring(4)))
            {
                seenMix = true;
                mix = opt.Substring(4);
            }
            else
            {
                error = "the options after the seed are box=on|off and mix=realistic|stress|blind, each once";
                boxOn = false;
                mix = null;
                return false;
            }
        }
        hasSeed = true;
        seed = int.Parse(digits, System.Globalization.CultureInfo.InvariantCulture);
        return true;
    }

    private static bool AllDigits(string s)
    {
        foreach (char c in s)
        {
            if (c < '0' || c > '9') return false;
        }
        return true;
    }
}
