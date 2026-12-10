using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR.Hands;
using UnityEngine.XR.Interaction.Toolkit.Inputs;

/// <summary>
/// First person: the operator's own hand meshes (XR Hands) and controller models drawn see-through at an adjustable
/// opacity, so the robot end effector under them stays visible (more or less of it, by the opacity). Kept per robot
/// (<see cref="RobotSettings.HandOpacity"/>), changed with the bar's "Hands" button (<see cref="Steps"/>).
/// Hands get one light uniform material (a tinted copy of the controller's URP Lit material: never Shader.Find);
/// the hand's depth-only pass stays, so a see-through hand does not show its own back side. Controllers keep their
/// look with alpha. 0 = nothing changed here (ControllerVisuals hides them while the bar is hidden, as before).
/// </summary>
public class HandModelFade
{
    public static readonly float[] Steps = { 0f, 0.25f, 0.5f, 0.75f, 1f };
    static readonly Color HandColour = new Color(0.93f, 0.93f, 0.93f, 1f);
    const int HandQueue = 3002;   // after the depth-only pass (3000), as the sample hand material

    class Swapped { public Renderer renderer; public Material[] original; public bool hand; }

    readonly List<Swapped> _swapped = new List<Swapped>();
    readonly List<Material> _made = new List<Material>();
    readonly HashSet<Object> _meshes = new HashSet<Object>();

    public float Opacity { get; private set; }
    // Renderers drawn with faded materials now (verification).
    public int Count => _swapped.Count;
    // The hand / controller meshes and the hand mesh controllers: ControllerVisuals leaves these alone while fading.
    public ICollection<Object> Meshes => _meshes;

    public static float Next(float opacity)
    {
        foreach (var s in Steps) if (s > opacity + 0.01f) return s;
        return Steps[0];
    }

    public static string Label(float opacity) => opacity <= 0f ? "Hands: off" : $"Hands: {Mathf.RoundToInt(opacity * 100f)} %";

    // 0 restores the original materials.
    public void Apply(float opacity)
    {
        opacity = Mathf.Clamp01(opacity);
        if (Mathf.Approximately(opacity, Opacity) && (opacity > 0f) == (_swapped.Count > 0)) return;
        Restore();
        Opacity = opacity;
        if (opacity <= 0f) return;

        var modality = Object.FindFirstObjectByType<XRInputModalityManager>();
        if (modality == null) return;
        var hands = new HashSet<Renderer>();
        foreach (var root in new[] { modality.leftHand, modality.rightHand })
            if (root != null)
                foreach (var m in root.GetComponentsInChildren<XRHandMeshController>(true))
                    if (m.handMeshRenderer != null) { hands.Add(m.handMeshRenderer); _meshes.Add(m); }
        var controllers = new List<Renderer>();
        foreach (var root in new[] { modality.leftController, modality.rightController })
            if (root != null)
                foreach (var t in root.GetComponentsInChildren<Transform>(true))
                    if (t.name.EndsWith("Controller Visual"))   // XRI starter rig: the controller model, not the poke / ray visuals
                        controllers.AddRange(t.GetComponentsInChildren<Renderer>(true));

        Material handMat = null;
        foreach (var r in controllers)
            foreach (var m in r.sharedMaterials)
                if (handMat == null && m != null && m.HasProperty("_Surface"))
                    handMat = Make(OverlayMaterials.Transparent(OverlayMaterials.Tinted(m, HudTheme.WithAlpha(HandColour, opacity))), HandQueue);

        foreach (var r in hands)
        {
            if (handMat == null) break;
            var mats = r.sharedMaterials;
            Keep(r, true);
            for (int i = 0; i < mats.Length; i++)   // same length: the affordances address materials by index
                if (mats[i] == null || !mats[i].shader.name.Contains("DepthOnly")) mats[i] = handMat;
            r.sharedMaterials = mats;
        }
        foreach (var r in controllers)
        {
            Keep(r, false);
            if (opacity >= 1f) continue;
            var mats = r.sharedMaterials;
            for (int i = 0; i < mats.Length; i++)
            {
                if (mats[i] == null || !mats[i].HasProperty("_Surface")) continue;
                var m = Make(OverlayMaterials.Transparent(new Material(mats[i])), -1);
                foreach (var p in new[] { "_BaseColor", "_Color" })
                    if (m.HasProperty(p)) { var c = m.GetColor(p); c.a *= opacity; m.SetColor(p, c); }
                mats[i] = m;
            }
            r.sharedMaterials = mats;
        }
        DevLog.Log("[TeleopHud]", $"hand models at {opacity:P0} ({hands.Count} hands, {controllers.Count} controller parts)");
    }

    void Keep(Renderer r, bool hand)
    {
        _swapped.Add(new Swapped { renderer = r, original = r.sharedMaterials, hand = hand });
        _meshes.Add(r);
    }

    Material Make(Material m, int queue)
    {
        if (queue > 0) m.renderQueue = queue;
        _made.Add(m);
        return m;
    }

    // The hand materials now drawn (verification): the faded copy's colour alpha, or -1 without one.
    public float HandAlpha()
    {
        foreach (var s in _swapped)
            if (s.hand && s.renderer != null)
                foreach (var m in s.renderer.sharedMaterials)
                    if (m != null && _made.Contains(m) && m.HasProperty("_BaseColor")) return m.GetColor("_BaseColor").a;
        return -1f;
    }

    void Restore()
    {
        foreach (var s in _swapped)
            if (s.renderer != null) s.renderer.sharedMaterials = s.original;
        _swapped.Clear();
        _meshes.Clear();
        foreach (var m in _made) if (m != null) Object.Destroy(m);
        _made.Clear();
        Opacity = 0f;
    }
}
