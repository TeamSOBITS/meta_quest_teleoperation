using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.XR;

/// <summary>
/// Floating rigs (<see cref="RobotProfile.modelAtTrackingOrigin"/>), controllers: the sticks move the operator through
/// the world like SOBIT HOME's base: left stick = linear x / y in the operator's frame, right stick left / right = turn
/// (about the head). Only with Control on, and each stick only with its trigger released (trigger + stick is the grip
/// blend in sobits_teleop). Hand tracking has no sticks, so nothing moves then.
/// Testing without hands on the sticks: sensor_msgs/Joy on <see cref="DebugTopic"/> (axes: left x, left y, right x)
/// stands in for the sticks for <see cref="DebugHoldS"/> after each message.
/// </summary>
public class FloatingLocomotion : MonoBehaviour
{
    public const float SpeedMps = 0.4f, TurnDegPs = 45f, Deadzone = 0.15f, TriggerFree = 0.2f;

    public const string DebugTopic = "/quest_debug/locomotion_stick";
    const float DebugHoldS = 0.3f;

    QuestControllerPublisher _publisher;
    Vector2 _debugLeft, _debugRight;
    float _debugUntil = -1f;

    void Start() => ROSConnection.GetOrCreateInstance().Subscribe<JoyMsg>(DebugTopic, m =>
    {
        if (m.axes == null || m.axes.Length < 3) return;
        _debugLeft = new Vector2(m.axes[0], m.axes[1]);
        _debugRight = new Vector2(m.axes[2], 0f);
        RobotModel.DebugNoCarry = m.axes.Length > 3 && m.axes[3] > 0.5f;   // A/B: 1 = old behaviour
        _debugUntil = Time.unscaledTime + DebugHoldS;
    });

    public static FloatingLocomotion Create(Transform parent)
    {
        var go = new GameObject("Floating Locomotion");
        go.transform.SetParent(parent, false);
        return go.AddComponent<FloatingLocomotion>();
    }

    // One frame: the step (m, operator frame, Unity axes: +z forward, +x right) and the turn (deg, + = right).
    public static (Vector3 step, float yawDeg) Step(Vector2 left, float leftTrigger, Vector2 right, float rightTrigger, float dt)
    {
        var step = Vector3.zero;
        if (leftTrigger <= TriggerFree && left.magnitude >= Deadzone)
            step = new Vector3(left.x, 0f, left.y) * (Shape(left.magnitude) / left.magnitude * SpeedMps * dt);
        float yaw = rightTrigger <= TriggerFree ? Mathf.Sign(right.x) * Shape(Mathf.Abs(right.x)) * TurnDegPs * dt : 0f;
        return (step, yaw);
    }

    static float Shape(float m) => Mathf.Clamp01((m - Deadzone) / (1f - Deadzone));

    // Debug runs: the right gripper root in tracking space every display frame (logcat "[LocoProbe]")
    RobotModel _model;
    bool _probing;
    readonly WaitForEndOfFrame _endOfFrame = new WaitForEndOfFrame();

    // After LateUpdate and rendering: the poses as drawn
    System.Collections.IEnumerator ProbeAtEndOfFrame()
    {
        _probing = true;
        while (Time.unscaledTime < _debugUntil) { yield return _endOfFrame; Probe(); }
        _probing = false;
    }

    void Probe()
    {
        if (_model == null) _model = FindFirstObjectByType<RobotModel>();
        var f = _model != null ? _model.Frame("right_mount_link") : null;
        var space = Camera.main != null ? Camera.main.transform.parent : null;
        if (f == null || space == null) return;
        var p = space.InverseTransformPoint(f.position);
        Debug.Log($"[LocoProbe] {Time.unscaledTimeAsDouble:F4} {p.x:F4} {p.y:F4} {p.z:F4} {(RobotModel.DebugNoCarry ? 0 : 1)}");
    }

    void Update()
    {
        if (!TrackingCalibration.Enabled) return;
        if (_publisher == null) _publisher = FindFirstObjectByType<QuestControllerPublisher>();
        if (_publisher == null || !_publisher.controlRobot) return;
        var l = InputDevices.GetDeviceAtXRNode(XRNode.LeftHand);
        var r = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
        Vector2 ls = default, rs = default;
        float lt = 1f, rt = 1f;   // a missing controller counts as held: no motion
        if (l.isValid && l.TryGetFeatureValue(CommonUsages.primary2DAxis, out ls)) l.TryGetFeatureValue(CommonUsages.trigger, out lt);
        if (r.isValid && r.TryGetFeatureValue(CommonUsages.primary2DAxis, out rs)) r.TryGetFeatureValue(CommonUsages.trigger, out rt);
        if (Time.unscaledTime < _debugUntil) { ls = _debugLeft; rs = _debugRight; lt = rt = 0f; if (!_probing) StartCoroutine(ProbeAtEndOfFrame()); }
        var (step, yaw) = Step(ls, lt, rs, rt, Time.deltaTime);
        TrackingCalibration.Move(step, yaw);
    }
}
