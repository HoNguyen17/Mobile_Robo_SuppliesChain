using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

/// <summary>One worker on /sim/workers: map frame, robot metres, ROS yaw (radians), speed in m/s.</summary>
public struct WorkerState
{
    public string Id;
    public string Class;
    public double X;
    public double Y;
    public double Yaw;
    public double V;

    public WorkerState(string id, string workerClass, double x, double y, double yaw, double v)
    {
        Id = id;
        Class = workerClass;
        X = x;
        Y = y;
        Yaw = yaw;
        V = v;
    }
}

/// <summary>
/// ADR-070: the payload of /sim/workers (std_msgs/String, JSON, 10 Hz). Ground truth for tools only (ADR-019 rule):
///   {"t": 12.3, "frame": "map", "workers": [{"id": "stepper", "class": "reactive", "x": 3.1, "y": 0.2, "yaw": -1.571, "v": 0.6}]}
/// /sim/npc_poses carries no id or class and its index shifts as workers start; this topic names each worker. Pure
/// (no MonoBehaviour, no ROS) so it is EditMode-tested.
/// </summary>
public static class WorkerFeed
{
    /// <summary>The JSON text of one message at simulation time <paramref name="simTimeS"/>.</summary>
    public static string ToJson(double simTimeS, IList<WorkerState> workers)
    {
        var sb = new StringBuilder(64 + 96 * (workers != null ? workers.Count : 0));
        sb.Append("{\"t\":").Append(Number(simTimeS, "0.###")).Append(",\"frame\":\"map\",\"workers\":[");
        if (workers != null)
        {
            for (int i = 0; i < workers.Count; i++)
            {
                WorkerState w = workers[i];
                if (i > 0) sb.Append(',');
                sb.Append("{\"id\":\"").Append(Clean(w.Id)).Append("\",\"class\":\"").Append(Clean(w.Class))
                  .Append("\",\"x\":").Append(Number(w.X, "0.###"))
                  .Append(",\"y\":").Append(Number(w.Y, "0.###"))
                  .Append(",\"yaw\":").Append(Number(w.Yaw, "0.###"))
                  .Append(",\"v\":").Append(Number(w.V, "0.###")).Append('}');
            }
        }
        sb.Append("]}");
        return sb.ToString();
    }

    /// <summary>Speed in m/s from two positions <paramref name="dt"/> seconds apart; 0 when dt is not positive.</summary>
    public static double Speed(double x0, double y0, double x1, double y1, double dt)
    {
        if (!(dt > 0.0)) return 0.0;
        double dx = x1 - x0, dy = y1 - y0;
        return Math.Sqrt(dx * dx + dy * dy) / dt;
    }

    /// <summary>
    /// A unique id per worker of one scenario: its name, or "w&lt;index&gt;" without one, with "_&lt;index&gt;" added when
    /// the name was taken. <paramref name="taken"/> collects the ids given so far.
    /// </summary>
    public static string UniqueId(string name, int index, ISet<string> taken)
    {
        string id = string.IsNullOrEmpty(name) ? "w" + index.ToString(CultureInfo.InvariantCulture) : name;
        if (taken != null)
        {
            if (taken.Contains(id)) id = id + "_" + index.ToString(CultureInfo.InvariantCulture);
            taken.Add(id);
        }
        return id;
    }

    private static string Clean(string text)
    {
        if (string.IsNullOrEmpty(text)) return "";
        var sb = new StringBuilder(text.Length);
        foreach (char c in text)
        {
            if (c == '"' || c == '\\' || c < ' ') continue;   // the id and class are plain words; drop what JSON would need escaped
            sb.Append(c);
        }
        return sb.ToString();
    }

    private static string Number(double value, string format)
    {
        if (double.IsNaN(value) || double.IsInfinity(value)) value = 0.0;
        return value.ToString(format, CultureInfo.InvariantCulture);
    }
}
