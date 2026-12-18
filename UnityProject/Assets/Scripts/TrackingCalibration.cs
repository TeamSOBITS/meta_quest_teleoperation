using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR;

/// <summary>
/// Floating rigs (<see cref="RobotProfile.modelAtTrackingOrigin"/>): base_footprint is the operator's spot at the last
/// recenter, the head over the floor facing the head's yaw. Every Quest pose sent to ROS (head, controllers, hand
/// joints, wrists) is relative to it, and the first-person model hangs there. Set when the robot scene starts, on the
/// Meta button long-press (trackingOriginUpdated) and by the bar's Recenter. Robots keep the raw tracking space.
/// </summary>
public class TrackingCalibration : MonoBehaviour
{
    // Frames to wait after a request: the head pose of the frame that fired trackingOriginUpdated can predate it.
    const int SettleFrames = 2;

    public static bool Enabled { get; private set; }
    // base_footprint in tracking space (the camera's parent: XR Origin / Camera Offset).
    public static Pose Origin { get; private set; } = Pose.identity;
    // Origin over the last seconds (t = Time.unscaledTimeAsDouble at each change), for poses computed earlier
    static readonly System.Collections.Generic.List<(double t, Pose o)> _history = new();
    const double HistoryS = 3.0;
    public static int Count { get; private set; }
    public static event Action Changed;

    static TrackingCalibration _instance;
    readonly List<XRInputSubsystem> _inputs = new List<XRInputSubsystem>();
    int _pending = -1;

    public static void Configure(bool enabled)
    {
        Enabled = enabled;
        Origin = Pose.identity;
        _history.Clear();
        Count = 0;
    }

    // Ask for a recenter at the head's pose a few frames from now (no-op for robots).
    public static void Request()
    {
        if (Enabled && _instance != null) _instance._pending = SettleFrames;
    }

    public static Pose Apply(Pose p)
    {
        if (!Enabled) return p;
        var inv = Quaternion.Inverse(Origin.rotation);
        return new Pose(inv * (p.position - Origin.position), inv * p.rotation);
    }

    // Joystick locomotion (FloatingLocomotion): the operator steps by `step` (m; +z forward = where the head faces,
    // +x right) and turns by `yawDeg` (+ = right) about the head. Origin moves the other way, so every pose sent moves
    // with the operator.
    public static void Move(Vector3 step, float yawDeg)
    {
        if (!Enabled || (step == Vector3.zero && yawDeg == 0f)) return;
        var head = HeadInTrackingSpace();
        Vector3 pivot = Vector3.zero;
        if (head != null)
        {
            var rel = Apply(head.Value);
            pivot = rel.position;
            step = FromHead(rel).rotation * step;   // the head's yaw in base_footprint's frame
        }
        pivot.y = 0f;
        var back = Quaternion.Euler(0f, -yawDeg, 0f);
        // Origin * M^-1, M = T(step) T(pivot) R(yaw) T(-pivot)
        Origin = new Pose(Origin.position + Origin.rotation * (pivot + back * (-pivot - step)), Origin.rotation * back);
        Remember();
        Changed?.Invoke();
    }

    static void Remember()
    {
        double now = Time.unscaledTimeAsDouble;
        _history.Add((now, Origin));
        while (_history.Count > 2 && _history[1].t < now - HistoryS) _history.RemoveAt(0);
    }

    // Origin as it was at local time t, interpolated between the kept changes (it changes every display frame while
    // the stick is held: picking one entry would jitter by a frame's step); the oldest / newest outside them.
    public static Pose OriginAt(double t)
    {
        int n = _history.Count;
        if (n == 0) return Origin;
        if (t >= _history[n - 1].t) return _history[n - 1].o;
        for (int i = n - 1; i > 0; i--)
        {
            var (ta, a) = _history[i - 1];
            var (tb, b) = _history[i];
            if (ta > t) continue;
            // a held stick moves Origin every frame; a gap longer than a few frames is a standstill, not a ramp
            if (tb - ta > 0.1) return a;
            float u = (float)((t - ta) / (tb - ta));
            return new Pose(Vector3.Lerp(a.position, b.position, u), Quaternion.Slerp(a.rotation, b.rotation, u));
        }
        return _history[0].o;
    }

    // The operator's spot: the head projected on the floor (y = 0 of the Floor tracking origin), turned to its yaw.
    public static Pose FromHead(Pose head)
    {
        Vector3 f = head.rotation * Vector3.forward;
        f.y = 0f;
        if (f.sqrMagnitude < 1e-6f) { f = head.rotation * Vector3.up; f.y = 0f; }   // looking straight up or down
        var yaw = f.sqrMagnitude < 1e-6f ? Quaternion.identity : Quaternion.LookRotation(f.normalized, Vector3.up);
        return new Pose(new Vector3(head.position.x, 0f, head.position.z), yaw);
    }

    // The head in tracking space (FirstPersonView.Head relative to the camera's parent); null without a head.
    public static Pose? HeadInTrackingSpace()
    {
        var head = FirstPersonView.Head;
        if (head == null) return null;
        var space = Camera.main != null ? Camera.main.transform.parent : null;
        if (space == null) return new Pose(head.position, head.rotation);
        return new Pose(space.InverseTransformPoint(head.position), Quaternion.Inverse(space.rotation) * head.rotation);
    }

    // Tracking space -> world (the camera's parent), for placing the model root at Origin.
    public static Pose ToWorld(Pose tracking)
    {
        var space = Camera.main != null ? Camera.main.transform.parent : null;
        if (space == null) return tracking;
        return new Pose(space.TransformPoint(tracking.position), space.rotation * tracking.rotation);
    }

    void OnEnable()
    {
        _instance = this;
        SubsystemManager.GetSubsystems(_inputs);
        foreach (var s in _inputs) s.trackingOriginUpdated += OnTrackingOriginUpdated;
        Request();
    }

    void OnDisable()
    {
        foreach (var s in _inputs)
            if (s != null) s.trackingOriginUpdated -= OnTrackingOriginUpdated;
        if (_instance == this) _instance = null;
    }

    void OnTrackingOriginUpdated(XRInputSubsystem _) => Request();

    void LateUpdate()
    {
        if (_pending < 0 || --_pending > 0) return;
        _pending = -1;
        var head = HeadInTrackingSpace();
        if (head == null) return;
        Origin = FromHead(head.Value);
        _history.Clear();   // a recenter is a jump: older poses go with the new spot
        Remember();
        Count++;
        DevLog.Log("Calib", $"recenter #{Count}: base_footprint at ({Origin.position.x:F2}, {Origin.position.z:F2}) " +
                   $"yaw {Origin.rotation.eulerAngles.y:F0}");
        Changed?.Invoke();
    }
}
