using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Hand retarget status feed for the HUD: each sobits_teleop hand_retarget node (one per retargeted side) publishes
/// std_msgs/String JSON on ~/status (TeleopConventions.HandRetargetStatusTopic), on change and at 2 Hz:
/// {"side", "hand", "backend", "mode", "state"} with state = waiting (no hand yet) | tracked | lost (the node holds
/// the last finger command). Per side: the newest message and its age; a side is shown while its node publishes
/// (age below <see cref="VlaStatusRule.StaleS"/>). Display only. Created by TeleopHud (one per robot screen); texts
/// and colours are in <see cref="HandStatusRule"/>.
/// </summary>
public class HandRetargetStatus : MonoBehaviour
{
    static ROSConnection _subscribedOn;   // each robot screen has its own ROSConnection (there is no Unsubscribe)
    static string _subscribedNs;
    static HandRetargetStatus Current;    // the live instance; the subscriptions forward to it

    [Serializable]
    public class Data { public string side = "", hand = "", backend = "", mode = "", state = "", input = ""; }

    readonly Data[] _msg = new Data[2];   // 0 = left, 1 = right
    readonly float[] _receivedAt = { float.NegativeInfinity, float.NegativeInfinity };

    public static int Index(string side) => side == TeleopConventions.LeftSide ? 0 : 1;

    public Data Latest(int side) => _msg[side];
    /// <summary>Seconds since side's newest message, -1 when none yet.</summary>
    public float AgeS(int side) => _msg[side] == null ? -1f : Time.unscaledTime - _receivedAt[side];
    /// <summary>side's retarget node is publishing.</summary>
    public bool Available(int side) => VlaStatusRule.IsAlive(AgeS(side));
    public bool AnyAvailable => Available(0) || Available(1);

    public static HandRetargetStatus Create(RobotProfile profile)
    {
        if (profile == null) return null;
        var go = new GameObject("Hand Retarget Status");
        var s = go.AddComponent<HandRetargetStatus>();
        Current = s;
        var ros = ROSConnection.GetOrCreateInstance();
        string ns = profile.robotNamespace ?? "";
        if (_subscribedOn == ros && _subscribedNs == ns) return s;   // subscribe once per connection and namespace
        _subscribedOn = ros;
        _subscribedNs = ns;
        foreach (var side in new[] { TeleopConventions.LeftSide, TeleopConventions.RightSide })
        {
            string topic = profile.FullTopic(string.Format(TeleopConventions.HandRetargetStatusTopic, side));
            ros.Subscribe<StringMsg>(topic, m => { if (Current != null) Current.OnMessage(m); });
        }
        return s;
    }

    void OnDestroy()
    {
        if (Current == this) Current = null;
    }

    internal void OnMessage(StringMsg m)
    {
        if (this == null || m == null || string.IsNullOrEmpty(m.data)) return;
        Data d;
        try { d = JsonUtility.FromJson<Data>(m.data); }
        catch (ArgumentException) { return; }
        if (d == null || (d.side != TeleopConventions.LeftSide && d.side != TeleopConventions.RightSide)) return;
        int k = Index(d.side);
        if (_msg[k] == null || _msg[k].state != d.state || _msg[k].mode != d.mode)
            DevLog.Log("HAND", $"{d.side} state={d.state} mode='{d.mode}' hand={d.hand} backend={d.backend}");
        _msg[k] = d;
        _receivedAt[k] = Time.unscaledTime;
    }
}

/// <summary>What the status strip's HAND group shows for one side (pure: unit-testable without a scene).</summary>
public static class HandStatusRule
{
    public const string Tracked = "tracked", Lost = "lost", Waiting = "waiting";

    /// <summary>Bold line: "L tracking", "L HOLD" (tracking lost, the hand holds its last command), "L no hand".</summary>
    public static string Label(int side, string state)
    {
        string s = side == 0 ? "L" : "R";
        return state == Tracked ? s + " tracking" : state == Lost ? s + " HOLD" : s + " no hand";
    }

    /// <summary>Muted line: "3finger · dex" (EN02-OP), "yubi · rules" (one-mode hands), "yubi · controller"
    /// (controller input: pose + trigger, no retargeting backend).</summary>
    public static string Detail(HandRetargetStatus.Data d)
    {
        if (d == null) return "";
        string what = string.IsNullOrEmpty(d.mode) || d.mode == "default" ? d.hand : d.mode;
        if (d.input == TeleopConventions.InputController) return $"{what} · controller";
        return string.IsNullOrEmpty(d.backend) ? what : $"{what} · {d.backend}";
    }

    /// <summary>Dot colour: Good while tracked, Warn while holding, muted before the first hand.</summary>
    public static Color Dot(string state) => state == Tracked ? HudTheme.Good : state == Lost ? HudTheme.Warn : HudTheme.Muted;

    /// <summary>Label colour: only the holding state needs attention.</summary>
    public static Color Text(string state) => state == Lost ? HudTheme.Warn : HudTheme.Muted;
}
