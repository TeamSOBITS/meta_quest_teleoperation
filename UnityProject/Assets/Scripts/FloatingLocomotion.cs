using UnityEngine;
using UnityEngine.XR;

/// <summary>
/// Floating rigs (<see cref="RobotProfile.modelAtTrackingOrigin"/>), controllers: the sticks move the operator through
/// the world like SOBIT HOME's base: left stick = linear x / y in the operator's frame, right stick left / right = turn
/// (about the head). Only with Control on, and each stick only with its trigger released (trigger + stick is the grip
/// blend in sobits_teleop). Hand tracking has no sticks, so nothing moves then.
/// </summary>
public class FloatingLocomotion : MonoBehaviour
{
    public const float SpeedMps = 0.4f, TurnDegPs = 45f, Deadzone = 0.15f, TriggerFree = 0.2f;

    QuestControllerPublisher _publisher;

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
        var (step, yaw) = Step(ls, lt, rs, rt, Time.deltaTime);
        TrackingCalibration.Move(step, yaw);
    }
}
