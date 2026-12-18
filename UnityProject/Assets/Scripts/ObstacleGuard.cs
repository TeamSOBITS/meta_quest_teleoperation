using System.Collections.Generic;
using Unity.XR.CoreUtils;
using UnityEngine;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;
using UnityEngine.XR.Interaction.Toolkit.Interactors;

/// <summary>
/// Real-world obstacles while passthrough is off: the walls, tables and furniture of the room's Space Setup
/// (Meta scene planes and bounding boxes, read at runtime; no meshes, nothing in the APK) appear as plain
/// outlines when the head or a hand / controller comes near them, fading in from <see cref="ShowFromM"/>
/// to fully drawn at <see cref="SolidAtM"/>. Floor and ceiling are left out. Hidden with passthrough on
/// (the room is visible then). Without a Space Setup or the scene permission there is simply nothing to draw.
/// </summary>
public class ObstacleGuard : MonoBehaviour
{
    public const float ShowFromM = 0.6f, SolidAtM = 0.2f;
    const float LineWidthM = 0.006f;
    const string ScenePermission = "com.oculus.permission.USE_SCENE";

    ARPlaneManager _planes;
    ARBoundingBoxManager _boxes;
    Material _source;
    Transform _head;
    readonly List<NearFarInteractor> _hands = new();
    readonly Dictionary<TrackableId, (LineRenderer line, Material mat)> _outlines = new();
    readonly List<Vector3> _probes = new();

    public static ObstacleGuard Create(Transform head)
    {
        var origin = FindFirstObjectByType<XROrigin>();
        if (origin == null) return null;
        var guard = origin.gameObject.AddComponent<ObstacleGuard>();
        guard._head = head;
        return guard;
    }

    void Start()
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        if (!UnityEngine.Android.Permission.HasUserAuthorizedPermission(ScenePermission))
            UnityEngine.Android.Permission.RequestUserPermission(ScenePermission);
#endif
        if (FindFirstObjectByType<ARSession>(FindObjectsInactive.Include) == null)
            new GameObject("AR Session").AddComponent<ARSession>();
        _planes = GetComponent<ARPlaneManager>() ?? gameObject.AddComponent<ARPlaneManager>();
        _planes.requestedDetectionMode = PlaneDetectionMode.Horizontal | PlaneDetectionMode.Vertical;
        _boxes = GetComponent<ARBoundingBoxManager>() ?? gameObject.AddComponent<ARBoundingBoxManager>();
        _hands.AddRange(FindObjectsByType<NearFarInteractor>(FindObjectsInactive.Include, FindObjectsSortMode.None));
        // Any scene material keeps a shader the build includes (never Shader.Find).
        foreach (var r in FindObjectsByType<MeshRenderer>(FindObjectsSortMode.None))
            if (r.sharedMaterial != null) { _source = r.sharedMaterial; break; }
    }

    void Update()
    {
        bool show = !PassthroughMode.Enabled && _source != null;
        _probes.Clear();
        if (_head != null) _probes.Add(_head.position);
        foreach (var h in _hands) if (h != null && h.isActiveAndEnabled) _probes.Add(h.transform.position);

        if (_planes != null)
            foreach (var p in _planes.trackables)
            {
                bool skip = (p.classifications & (PlaneClassifications.Floor | PlaneClassifications.Ceiling)) != 0;
                Draw(p.trackableId, p.transform, show && !skip, PlaneDistance(p), () => PlaneOutline(p));
            }
        if (_boxes != null)
            foreach (var b in _boxes.trackables)
                Draw(b.trackableId, b.transform, show, BoxDistance(b), () => BoxOutline(b.size));
    }

    void Draw(TrackableId id, Transform t, bool show, float dist, System.Func<Vector3[]> outline)
    {
        float a = show ? Mathf.Clamp01((ShowFromM - dist) / (ShowFromM - SolidAtM)) : 0f;
        if (!_outlines.TryGetValue(id, out var o))
        {
            if (a <= 0f) return;
            var line = new GameObject("Obstacle Outline").AddComponent<LineRenderer>();
            line.transform.SetParent(t, false);
            line.useWorldSpace = false;
            line.startWidth = line.endWidth = LineWidthM;
            line.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            var mat = OverlayMaterials.Transparent(OverlayMaterials.Tinted(_source, HudTheme.Warn));
            line.sharedMaterial = mat;
            o = (line, mat);
            _outlines[id] = o;
        }
        if (o.line == null) { _outlines.Remove(id); return; }   // trackable removed
        o.line.enabled = a > 0f;
        if (a <= 0f) return;
        var pts = outline();
        o.line.positionCount = pts.Length;
        o.line.SetPositions(pts);
        var c = HudTheme.Warn; c.a = a;
        if (o.mat.HasProperty("_BaseColor")) o.mat.SetColor("_BaseColor", c);
        if (o.mat.HasProperty("_Color")) o.mat.SetColor("_Color", c);
    }

    // Nearest probe to the plane's polygon, approximated by its rectangle (plane space: y = normal).
    float PlaneDistance(ARPlane p)
    {
        float best = float.MaxValue;
        var e = p.extents;
        var c = p.centerInPlaneSpace;
        foreach (var w in _probes)
        {
            var l = p.transform.InverseTransformPoint(w);
            var q = new Vector3(Mathf.Clamp(l.x, c.x - e.x, c.x + e.x), 0f, Mathf.Clamp(l.z, c.y - e.y, c.y + e.y));
            best = Mathf.Min(best, Vector3.Distance(w, p.transform.TransformPoint(q)));
        }
        return best;
    }

    // Nearest probe to the box (local frame centred, axes = the box's; `size` in metres).
    float BoxDistance(ARBoundingBox b)
    {
        float best = float.MaxValue;
        var h = b.size * 0.5f;
        foreach (var w in _probes)
        {
            var l = b.transform.InverseTransformPoint(w);
            var q = new Vector3(Mathf.Clamp(l.x, -h.x, h.x), Mathf.Clamp(l.y, -h.y, h.y), Mathf.Clamp(l.z, -h.z, h.z));
            best = Mathf.Min(best, Vector3.Distance(w, b.transform.TransformPoint(q)));
        }
        return best;
    }

    static Vector3[] PlaneOutline(ARPlane p)
    {
        var b = p.boundary;
        var pts = new Vector3[b.Length + 1];
        for (int i = 0; i < b.Length; i++) pts[i] = new Vector3(b[i].x, 0f, b[i].y);
        pts[b.Length] = pts[0];
        return pts;
    }

    // One polyline over all 12 edges (some retraced).
    static Vector3[] BoxOutline(Vector3 size)
    {
        var h = size * 0.5f;
        Vector3 V(int x, int y, int z) => new Vector3(x * h.x, y * h.y, z * h.z);
        Vector3 b0 = V(-1, -1, -1), b1 = V(1, -1, -1), b2 = V(1, -1, 1), b3 = V(-1, -1, 1);
        Vector3 t0 = V(-1, 1, -1), t1 = V(1, 1, -1), t2 = V(1, 1, 1), t3 = V(-1, 1, 1);
        return new[] { b0, b1, b2, b3, b0, t0, t1, b1, t1, t2, b2, t2, t3, b3, t3, t0 };
    }
}
