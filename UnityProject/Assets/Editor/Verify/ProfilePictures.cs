// Renders a robot model's selection-card picture: 3/4 perspective view, transparent background, to SHOTS_DIR.
// Env: VERIFY_ROBOT (prefab name, default YUBI_FLOATING), SHOTS_DIR (default /tmp/shots), PIC_YAW / PIC_PITCH (deg),
// PIC_HIDE (side whose links are hidden, default "left": one hand fills the card).
// Run: tools/verify.sh --suite ProfilePictures   (copy the PNG to Assets/UI/RobotSelection and set the profile's picture)
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class ProfilePictures
{
    const int W = 1200, H = 850;

    public static void Run()
    {
        try { Go(); EditorApplication.Exit(0); }
        catch (System.Exception e) { Debug.LogError("PICTURES: " + e); EditorApplication.Exit(1); }
    }

    static float Env(string key, float fallback)
    {
        string v = System.Environment.GetEnvironmentVariable(key);
        return float.TryParse(v, System.Globalization.NumberStyles.Float,
            System.Globalization.CultureInfo.InvariantCulture, out float f) ? f : fallback;
    }

    // A link of that side: some ancestor is named <side>_... or hand_<side>_... (YUBI's right hand has a
    // right_left_finger, so a plain substring match would hide one of its fingers).
    static bool OnSide(Transform t, string side)
    {
        for (var a = t; a != null; a = a.parent)
            if (a.name.StartsWith(side + "_") || a.name.StartsWith("hand_" + side + "_")) return true;
        return false;
    }

    static void Go()
    {
        string outDir = System.Environment.GetEnvironmentVariable("SHOTS_DIR");
        if (string.IsNullOrEmpty(outDir)) outDir = "/tmp/shots";
        Directory.CreateDirectory(outDir);
        string name = System.Environment.GetEnvironmentVariable("VERIFY_ROBOT") ?? "YUBI_FLOATING";
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Robots/Models/" + name + ".prefab");
        var robot = (GameObject)PrefabUtility.InstantiatePrefab(prefab);

        var key = new GameObject("Key").AddComponent<Light>();
        key.type = LightType.Directional; key.intensity = 1.6f; key.shadows = LightShadows.None;
        key.transform.rotation = Quaternion.Euler(35, -30, 0);
        var fill = new GameObject("Fill").AddComponent<Light>();
        fill.type = LightType.Directional; fill.intensity = 0.6f; fill.shadows = LightShadows.None;
        fill.transform.rotation = Quaternion.Euler(20, 150, 0);
        RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
        RenderSettings.ambientLight = new Color(0.55f, 0.55f, 0.6f);

        string hide = System.Environment.GetEnvironmentVariable("PIC_HIDE") ?? "left";
        Bounds b = default; bool first = true;
        foreach (var r in robot.GetComponentsInChildren<Renderer>())
        {
            if (hide.Length > 0 && OnSide(r.transform, hide)) { r.enabled = false; continue; }
            if (first) { b = r.bounds; first = false; } else b.Encapsulate(r.bounds);
        }
        Debug.Log("PICTURES: " + name + " bounds " + b);

        var cam = new GameObject("Cam").AddComponent<Camera>();
        cam.clearFlags = CameraClearFlags.SolidColor; cam.backgroundColor = new Color(0, 0, 0, 0);
        cam.fieldOfView = 25f; cam.nearClipPlane = 0.01f; cam.farClipPlane = 50f;
        cam.aspect = (float)W / H;
        // Front 3/4 view (yaw about up, pitch down), distance fitting the bounding sphere.
        // Per-model view: the fingers toward the viewer, both visible.
        Vector2 view = name == "YUBI_FLOATING" ? new Vector2(200f, 25f)
                     : name == "EN02_OP_FLOATING" ? new Vector2(300f, 25f) : new Vector2(150f, 22f);
        var rot = Quaternion.Euler(Env("PIC_PITCH", view.y), Env("PIC_YAW", view.x), 0);
        float radius = b.extents.magnitude;
        float dist = radius / Mathf.Sin(Mathf.Deg2Rad * cam.fieldOfView * 0.5f) * 0.95f;
        cam.transform.rotation = rot;
        cam.transform.position = b.center - rot * Vector3.forward * dist;

        // Shaders compile synchronously, else the first frame draws placeholders.
        EditorSettings.asyncShaderCompilation = false;
        // Supersample 2x (no MSAA in batch mode) and downscale on readback.
        var rt = new RenderTexture(W * 2, H * 2, 24, RenderTextureFormat.ARGB32);
        cam.targetTexture = rt;
        cam.Render();
        cam.Render();
        var small = new RenderTexture(W, H, 0, RenderTextureFormat.ARGB32);
        Graphics.Blit(rt, small);
        rt = small;
        RenderTexture.active = rt;
        var tex = new Texture2D(W, H, TextureFormat.RGBA32, false);
        tex.ReadPixels(new Rect(0, 0, W, H), 0, 0); tex.Apply();
        RenderTexture.active = null;
        string p = System.IO.Path.Combine(outDir, name.ToLowerInvariant() + ".png");
        File.WriteAllBytes(p, tex.EncodeToPNG());
        Debug.Log("PICTURES: wrote " + p);
    }
}
