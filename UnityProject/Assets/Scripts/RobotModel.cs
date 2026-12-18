using System;
using System.Collections.Generic;
using RosMessageTypes.Tf2;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

/// <summary>
/// Life-size 3D model of the robot that follows its joints live. The model comes from
/// <see cref="RobotProfile.modelPrefab"/>: one GameObject per URDF link (each a child of its parent
/// link, tagged with a <see cref="RobotLink"/>), with every fixed joint already baked in.
///
/// Moving joints arrive on /tf (robot_state_publisher publishes every non-fixed joint in each
/// message). A transform is only used when its parent and child frames are exactly the link's
/// URDF parent and name (an optional "<robotNamespace>/" prefix on the frame ids is ignored, as a
/// robot launched with enable_tf_prefix:=true publishes); this drops odom -> base_footprint, the headset's and controllers' own
/// frames echoed back by the endpoint, and other robots' frames. The latest pose per link is
/// applied in LateUpdate (the pose is the full parent -> child transform, so it replaces the
/// link's local pose). /tf_static is not used: it is latched, and the endpoint's subscriber may
/// never receive it.
///
/// Subscribes once on the scene's ROSConnection; the callback ignores messages once this
/// component is gone (the connector has no safe Unsubscribe, see RobotPresence).
///
/// Hand variants (<see cref="RobotProfile.handVariants"/>): a model may carry two end effectors per arm. Per side the
/// first variant is shown; when a transform of a link inside another variant's subtrees arrives (its finger joints),
/// that variant is shown instead and the other hidden. Links both variants have but attach differently are pinned to
/// the active variant's copy ("&lt;link&gt;__&lt;variant&gt;"), so frames like hand_*_end_effector_link (ArmTargets,
/// HandCamPip) follow the hand in use; the pinned link's own meshes are hidden.
/// </summary>
[DefaultExecutionOrder(150)]
public class RobotModel : MonoBehaviour
{
    const float HzWindowSeconds = 1f;

    class Link
    {
        public RobotLink info;
        public Transform transform;
        public bool hasPose;
        public Vector3 position;
        public Quaternion rotation;
        public double stamp = -1.0;   // header stamp (s) of the newest transform
        public bool onRoot;           // parent is the model root or base_footprint (floating rigs: gripper roots, head camera)
        public Pose origin;           // TrackingCalibration.Origin when the sim computed the pose (OnTf)
        public Pose shown; public bool hasShown;   // onRoot: the drawn pose in tracking space (low-passed)
    }

    class Pin
    {
        public Transform shared, copy, parent;
        public Vector3 position;
        public Quaternion rotation;
        public List<Renderer> renderers;   // the shared link's own meshes (not its children's)
    }

    class Variant
    {
        public RobotProfile.HandVariant info;
        public readonly List<Transform> roots = new List<Transform>();
        public readonly List<Pin> pins = new List<Pin>();
    }

    string _namespace;
    readonly Dictionary<string, Link> _links = new Dictionary<string, Link>();
    readonly List<Variant> _variants = new List<Variant>();
    readonly Dictionary<Link, Variant> _variantOf = new Dictionary<Link, Variant>();
    readonly Variant[] _active = new Variant[3], _pending = new Variant[3];   // by RobotProfile.Side
    int _messagesInWindow;
    bool _firstAccepted;
    float _windowStart;

    public Transform Root => transform;
    // /tf messages per second that carried at least one transform of this robot (1 s window).
    public float TfHz { get; private set; }
    // Transforms applied to links so far.
    public int AcceptedTransforms { get; private set; }
    public int LinkCount => _links.Count;
    // Raised once, with the first accepted transform.
    public event Action Updated;

    // Newest /tf stamp (s) among the links that move `frame` (itself and its ancestors), -1 if none came yet:
    // the time the frame's current pose belongs to.
    public double PoseStamp(Transform frame)
    {
        double newest = -1.0;
        if (frame == null) return newest;
        foreach (var l in _links.Values)
            if (l.hasPose && l.stamp > newest && frame.IsChildOf(l.transform)) newest = l.stamp;
        return newest;
    }

    public Transform Frame(string name)
        => !string.IsNullOrEmpty(name) && _links.TryGetValue(name, out var l) ? l.transform : null;

    // Name of the hand variant shown on a side, null when the profile has none for it.
    public string HandVariant(RobotProfile.Side side) => _active[(int)side]?.info.name;

    // Creates the model from the profile's prefab under `parent` and starts following /tf.
    // Returns null (after logging) when the robot has no model.
    // Debug A/B (FloatingLocomotion's debug topic): roots shown as received, without the locomotion carry
    public static bool DebugNoCarry;
    const float RootFilterS = 0.03f;

    public static RobotModel Create(RobotProfile profile, Transform parent)
    {
        if (profile == null || profile.modelPrefab == null)
        {
            Debug.LogWarning("FPV: robot has no model prefab");
            return null;
        }
        var go = Instantiate(profile.modelPrefab, parent, false);
        go.name = profile.modelPrefab.name;
        var model = go.AddComponent<RobotModel>();
        model._namespace = profile.robotNamespace;
        model.Init();
        model.InitVariants(profile.handVariants);
        return model;
    }

    void Init()
    {
        foreach (var r in GetComponentsInChildren<Renderer>(true))
            if (!(r is LineRenderer || r is TrailRenderer)) _meshes.Add(r);
        foreach (var info in GetComponentsInChildren<RobotLink>(true))
        {
            if (string.IsNullOrEmpty(info.frame) || _links.ContainsKey(info.frame)) continue;
            _links[info.frame] = new Link { info = info, transform = info.transform };
        }
        if (_links.Count == 0)
            Debug.LogWarning($"FPV: model {name} has no RobotLink components; nothing will move");
        foreach (var l in _links.Values)
            l.onRoot = !l.info.isRoot && _links.TryGetValue(l.info.parentFrame ?? "", out var p)
                       && (p.info.isRoot || p.info.frame == "base_footprint");   // floating rigs: world -> base_footprint (identity)

        _windowStart = Time.unscaledTime;
        var ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<TFMessageMsg>(RosNames.Tf, OnTf);
    }

    // Local time minus /tf stamp, as the minimum over the last second (the fastest delivery): maps a pose's stamp to
    // the local time it was computed at, without the arrival jitter. Follows a sim running slower than real time.
    readonly System.Collections.Generic.Queue<(double t, double d)> _stampOffsets = new();
    double StampToLocal(double stamp)
    {
        double now = Time.unscaledTimeAsDouble, d = now - stamp, min = d;
        _stampOffsets.Enqueue((now, d));
        while (_stampOffsets.Peek().t < now - 1.0) _stampOffsets.Dequeue();
        foreach (var s in _stampOffsets) min = System.Math.Min(min, s.d);
        return min;
    }

    void OnTf(TFMessageMsg msg)
    {
        if (this == null || !isActiveAndEnabled) return;
        if (msg == null || msg.transforms == null) return;

        bool any = false;
        foreach (var t in msg.transforms)
        {
            if (t == null || t.child_frame_id == null || t.header == null || t.transform == null) continue;
            if (!_links.TryGetValue(StripNamespace(t.child_frame_id, _namespace), out var link)) continue;
            if (link.info.isRoot || StripNamespace(t.header.frame_id, _namespace) != link.info.parentFrame) continue;

            link.position = t.transform.translation.From<FLU>();
            link.rotation = t.transform.rotation.From<FLU>();
            link.hasPose = true;
            link.origin = link.onRoot && TrackingCalibration.Enabled && link.stamp >= 0.0
                ? TrackingCalibration.OriginAt(link.stamp + StampToLocal(link.stamp)) : TrackingCalibration.Origin;
            if (t.header.stamp != null) link.stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9;
            if (_variantOf.TryGetValue(link, out var v) && _active[(int)v.info.side] != v) _pending[(int)v.info.side] = v;
            AcceptedTransforms++;
            any = true;
        }
        if (!any) return;

        _messagesInWindow++;
        if (!_firstAccepted)
        {
            _firstAccepted = true;
            Updated?.Invoke();
        }
    }

    void LateUpdate()
    {
        for (int side = 0; side < _pending.Length; side++)
            if (_pending[side] != null) { Activate(_pending[side]); _pending[side] = null; }
        foreach (var link in _links.Values)
        {
            if (!link.hasPose) continue;
            if (link.onRoot && TrackingCalibration.Enabled && !DebugNoCarry)
            {
                // Joystick locomotion moves the root every display frame, /tf comes slower: carry the pose with the
                // operator since it arrived, so it does not slide with the root and snap back at the next message.
                // In tracking space the pose is origin * pose; a short low-pass takes out the timing noise left by
                // mapping sim stamps to local time (sim steps are not wall-clock regular)
                var target = new Pose(link.origin.position + link.origin.rotation * link.position, link.origin.rotation * link.rotation);
                float a = link.hasShown ? 1f - Mathf.Exp(-Time.unscaledDeltaTime / RootFilterS) : 1f;
                link.shown = new Pose(Vector3.Lerp(link.shown.position, target.position, a), Quaternion.Slerp(link.shown.rotation, target.rotation, a));
                link.hasShown = true;
                var o = TrackingCalibration.Origin;
                var inv = Quaternion.Inverse(o.rotation);
                link.transform.localPosition = inv * (link.shown.position - o.position);
                link.transform.localRotation = inv * link.shown.rotation;
                continue;
            }
            link.transform.localPosition = link.position;
            link.transform.localRotation = link.rotation;
        }

        float now = Time.unscaledTime;
        if (now - _windowStart >= HzWindowSeconds)
        {
            TfHz = _messagesInWindow / (now - _windowStart);
            _messagesInWindow = 0;
            _windowStart = now;
        }
    }

    void InitVariants(RobotProfile.HandVariant[] variants)
    {
        if (variants == null) return;
        foreach (var info in variants)
        {
            if (info == null || string.IsNullOrEmpty(info.name)) continue;
            var v = new Variant { info = info };
            foreach (var r in info.roots ?? Array.Empty<string>())
            {
                var root = Frame(r);
                if (root == null) { Debug.LogWarning($"FPV: hand variant {info.name} root '{r}' not in the model"); continue; }
                v.roots.Add(root);
                foreach (var rl in root.GetComponentsInChildren<RobotLink>(true))
                {
                    if (string.IsNullOrEmpty(rl.frame) || !_links.TryGetValue(rl.frame, out var link)) continue;
                    _variantOf[link] = v;
                    string suffix = "__" + info.name;
                    if (!rl.frame.EndsWith(suffix, StringComparison.Ordinal)) continue;
                    var shared = Frame(rl.frame.Substring(0, rl.frame.Length - suffix.Length));
                    if (shared != null) v.pins.Add(NewPin(shared, rl.transform));
                }
            }
            if (v.roots.Count > 0) _variants.Add(v);
        }
        // Per side: the first variant listed is shown until another one's joints arrive.
        foreach (var v in _variants)
        {
            int side = (int)v.info.side;
            if (_active[side] == null) Activate(v);
            else Show(v, false);
        }
    }

    static Pin NewPin(Transform shared, Transform copy)
    {
        var own = new List<Renderer>();
        foreach (var r in shared.GetComponentsInChildren<Renderer>(true))
            if (r.GetComponentInParent<RobotLink>()?.transform == shared) own.Add(r);
        return new Pin { shared = shared, copy = copy, parent = shared.parent, position = shared.localPosition,
                         rotation = shared.localRotation, renderers = own };
    }

    void Activate(Variant v)
    {
        int side = (int)v.info.side;
        var old = _active[side];
        if (old == v) return;
        if (old != null) Show(old, false);
        Show(v, true);
        _active[side] = v;
        if (old != null) DevLog.Log("FPV", $"hand {v.info.side}: {old.info.name} -> {v.info.name}");
    }

    // Shows or hides a variant's subtrees; showing pins the shared links to its copies, hiding releases them.
    static void Show(Variant v, bool on)
    {
        foreach (var p in v.pins)
        {
            if (on) { p.shared.SetParent(p.copy, false); p.shared.localPosition = Vector3.zero; p.shared.localRotation = Quaternion.identity; }
            else if (p.shared.parent == p.copy) { p.shared.SetParent(p.parent, false); p.shared.localPosition = p.position; p.shared.localRotation = p.rotation; }
            foreach (var r in p.renderers) if (r != null) r.enabled = !on;
        }
        foreach (var root in v.roots) root.gameObject.SetActive(on);
    }

    // --- Meshes: the bar's "Robot model" toggle and "Robot" opacity; the links follow /tf either way. Only the
    // prefab's own renderers (overlays hung on links keep theirs); forceRenderingOff leaves `enabled` to the
    // variants and hidden links. ---

    readonly List<Renderer> _meshes = new List<Renderer>();
    readonly Dictionary<Renderer, Material[]> _opaque = new Dictionary<Renderer, Material[]>();
    readonly List<Material> _faded = new List<Material>();
    public bool MeshesShown { get; private set; } = true;
    public float Opacity { get; private set; } = 1f;

    public void SetMeshes(bool shown, float opacity)
    {
        MeshesShown = shown;
        foreach (var r in _meshes) if (r != null) r.forceRenderingOff = !shown;
        opacity = Mathf.Clamp01(opacity);
        if (Mathf.Approximately(opacity, Opacity)) return;
        RestoreMaterials();
        Opacity = opacity;
        if (opacity >= 1f) return;
        var copies = new Dictionary<Material, Material>();   // one faded copy per material
        foreach (var r in _meshes)
        {
            if (r == null) continue;
            var mats = r.sharedMaterials;
            _opaque[r] = (Material[])mats.Clone();
            for (int i = 0; i < mats.Length; i++)
            {
                if (mats[i] == null || !mats[i].HasProperty("_Surface")) continue;
                if (!copies.TryGetValue(mats[i], out var m))
                {
                    m = OverlayMaterials.Transparent(new Material(mats[i]));
                    foreach (var prop in new[] { "_BaseColor", "_Color" })
                        if (m.HasProperty(prop)) { var c = m.GetColor(prop); c.a *= opacity; m.SetColor(prop, c); }
                    copies[mats[i]] = m;
                    _faded.Add(m);
                }
                mats[i] = m;
            }
            r.sharedMaterials = mats;
        }
    }

    void RestoreMaterials()
    {
        foreach (var kv in _opaque) if (kv.Key != null) kv.Key.sharedMaterials = kv.Value;
        _opaque.Clear();
        foreach (var m in _faded) if (m != null) Destroy(m);
        _faded.Clear();
        Opacity = 1f;
    }

    void OnDestroy()
    {
        foreach (var m in _faded) if (m != null) Destroy(m);
    }

    // "<ns>/base_footprint" -> "base_footprint"; frame ids without that prefix pass unchanged.
    public static string StripNamespace(string frame, string ns)
    {
        if (string.IsNullOrEmpty(ns) || string.IsNullOrEmpty(frame) || frame.Length <= ns.Length + 1) return frame;
        return frame[ns.Length] == '/' && frame.StartsWith(ns, StringComparison.Ordinal) ? frame.Substring(ns.Length + 1) : frame;
    }

    // Show / hide the visuals of every link whose frame starts with one of `prefixes`
    // (a link's own visuals only, not those of its child links).
    public void SetLinksVisible(IEnumerable<string> prefixes, bool visible)
    {
        if (prefixes == null) return;
        var list = new List<string>(prefixes);
        foreach (var r in GetComponentsInChildren<Renderer>(true))
        {
            var owner = r.GetComponentInParent<RobotLink>();
            if (owner == null || string.IsNullOrEmpty(owner.frame)) continue;
            foreach (var p in list)
                if (!string.IsNullOrEmpty(p) && owner.frame.StartsWith(p, StringComparison.Ordinal))
                {
                    r.enabled = visible;
                    break;
                }
        }
    }
}
