using System.Collections.Generic;
using Unity.XR.CoreUtils;
using UnityEngine;
using UnityEngine.XR.Hands;

/// <summary>
/// Ghost of the operator's own hand next to the robot hand it drives (first person). While a side's hand is tracked
/// (XR Hands) and its sobits_teleop hand_retarget node publishes (<see cref="HandRetargetStatus"/>), the 26 joints are
/// drawn as five thin translucent chains (thumb, index, middle, ring, little: wrist -> metacarpal ... -> tip) in the
/// side's arm colour (left accent, right warn, as <see cref="ArmTargets"/>). Placement: the palm joint sits on the arm's
/// end effector frame in the model (it follows the active hand variant), the hand keeps the operator's own
/// orientation; so it shows the hand shape the retargeting sees, not where the hand is. Created by the
/// ViewController in the first-person layout while the model is on.
/// </summary>
[DefaultExecutionOrder(260)]
public class HandGhost : MonoBehaviour
{
    const float LineWidthM = 0.003f, TipM = 0.008f, Alpha = 0.55f;

    class Side
    {
        public int index;   // 0 left, 1 right
        public Transform effector;
        public readonly LineRenderer[] chains = new LineRenderer[HandGhostRule.Chains.Length];
        public readonly Transform[] tips = new Transform[HandGhostRule.Chains.Length];
        public bool shown;
    }

    readonly List<Side> _sides = new List<Side>();
    readonly Pose[] _poses = new Pose[HandGhostRule.JointCount];
    readonly Vector3[] _world = new Vector3[HandGhostRule.JointCount];
    System.Func<HandRetargetStatus> _status;
    Transform _trackables;   // XR Origin space of the hand joints

    // Verification only (Editor, no XR): fills the 26 joint poses of side 0 / 1, false = not tracked.
    public static System.Func<int, Pose[], bool> DebugSource;

    public bool LeftShown => _sides.Count > 0 && _sides[0].shown;
    public bool RightShown => _sides.Count > 1 && _sides[1].shown;

    public static HandGhost Create(RobotModel model, RobotProfile profile, System.Func<HandRetargetStatus> status)
    {
        if (model == null || profile == null) return null;
        var source = OverlayMaterials.Source(model);
        if (source == null) return null;
        var go = new GameObject("Hand Ghost");
        var g = go.AddComponent<HandGhost>();
        g._status = status;
        var origin = FindFirstObjectByType<XROrigin>();
        g._trackables = origin != null ? origin.TrackablesParent : null;
        foreach (var arm in profile.arms)
        {
            if (arm.side != RobotProfile.Side.Left && arm.side != RobotProfile.Side.Right) continue;
            var colour = HudTheme.WithAlpha(arm.side == RobotProfile.Side.Left ? HudTheme.Accent : HudTheme.Warn, Alpha);
            g.AddSide(arm.side == RobotProfile.Side.Left ? 0 : 1, model.Frame(arm.effectorFrame),
                      OverlayMaterials.Transparent(OverlayMaterials.Tinted(source, colour)));
        }
        return g;
    }

    void AddSide(int index, Transform effector, Material material)
    {
        if (effector == null) return;
        var side = new Side { index = index, effector = effector };
        string name = index == 0 ? "Left" : "Right";
        for (int c = 0; c < HandGhostRule.Chains.Length; c++)
        {
            var line = new GameObject($"Ghost {name} Chain {c}").AddComponent<LineRenderer>();
            line.transform.SetParent(transform, false);
            line.sharedMaterial = material;
            line.useWorldSpace = true;
            line.positionCount = HandGhostRule.Chains[c].Length;
            line.startWidth = line.endWidth = LineWidthM;
            line.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            line.enabled = false;
            side.chains[c] = line;
            var tip = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            tip.name = $"Ghost {name} Tip {c}";
            var collider = tip.GetComponent<Collider>();
            if (collider != null) Destroy(collider);
            tip.GetComponent<MeshRenderer>().sharedMaterial = material;
            tip.transform.SetParent(transform, false);
            tip.transform.localScale = Vector3.one * TipM;
            tip.SetActive(false);
            side.tips[c] = tip.transform;
        }
        _sides.Add(side);
    }

    void LateUpdate()
    {
        // After RobotModel (150), FirstPersonView (200) and ArmTargets (250): the effector frames are final.
        var hands = HudInput.Hands;
        var status = _status?.Invoke();
        foreach (var s in _sides)
        {
            bool tracked = DebugSource != null ? DebugSource(s.index, _poses)
                         : hands != null && hands.running && Read(s.index == 0 ? hands.leftHand : hands.rightHand);
            bool show = tracked && status != null && status.Available(s.index);
            if (show)
            {
                var origin = _trackables;
                HandGhostRule.Place(_poses, origin != null ? origin.rotation : Quaternion.identity, s.effector.position, _world);
                for (int c = 0; c < HandGhostRule.Chains.Length; c++)
                {
                    var chain = HandGhostRule.Chains[c];
                    for (int k = 0; k < chain.Length; k++) s.chains[c].SetPosition(k, _world[chain[k]]);
                    s.tips[c].position = _world[chain[chain.Length - 1]];
                }
            }
            if (show == s.shown) continue;
            s.shown = show;
            for (int c = 0; c < HandGhostRule.Chains.Length; c++)
            {
                s.chains[c].enabled = show;
                s.tips[c].gameObject.SetActive(show);
            }
        }
    }

    bool Read(XRHand hand)
    {
        if (!hand.isTracked) return false;
        for (int i = 0; i < HandGhostRule.JointCount; i++)
            if (!hand.GetJoint(XRHandJointIDUtility.FromIndex(i)).TryGetPose(out _poses[i])) return false;
        return true;
    }
}

/// <summary>The ghost's geometry (pure: unit-testable without XR).</summary>
public static class HandGhostRule
{
    public const int JointCount = 26, Wrist = 0, Palm = 1;
    // XR Hands order (XRHandJointID - 1): thumb 2-5, index 6-10, middle 11-15, ring 16-20, little 21-25.
    public static readonly int[][] Chains =
    {
        new[] { 0, 2, 3, 4, 5 },
        new[] { 0, 6, 7, 8, 9, 10 },
        new[] { 0, 11, 12, 13, 14, 15 },
        new[] { 0, 16, 17, 18, 19, 20 },
        new[] { 0, 21, 22, 23, 24, 25 },
    };

    /// <summary>World positions: the joints (XR Origin space) rotated by the origin's rotation, palm at `anchor`.</summary>
    public static void Place(Pose[] joints, Quaternion originRotation, Vector3 anchor, Vector3[] world)
    {
        var palm = joints[Palm].position;
        for (int i = 0; i < JointCount; i++) world[i] = anchor + originRotation * (joints[i].position - palm);
    }
}
