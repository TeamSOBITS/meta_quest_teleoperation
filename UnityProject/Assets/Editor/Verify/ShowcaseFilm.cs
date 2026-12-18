// Films the app's first-person layout on a live floating rig, without a headset: connects to the running
// ros_tcp_endpoint (127.0.0.1), opens SHOWCASE_ROBOT (default YUBI_FLOATING) with Control off, and moves the
// editor head along the sim head camera's pose target (as head_follow would from the headset), so the head
// panel, drawn grippers and HUD line up as they do in the Quest. Frames: $SHOWCASE_DIR/frame_*.jpg + times.txt.
// $SHOWCASE_DIR/ready is written once TF and images arrive; filming stops when $SHOWCASE_DIR/stop appears.
// Run: tools/verify.sh --suite ShowcaseFilm (with SHOWCASE_DIR set)
using System;
using System.Collections;
using System.IO;
using System.Text;
using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Object = UnityEngine.Object;

public static class ShowcaseFilm
{
    static IEnumerator _run; static double _until; static int _fail;
    const int Width = 1280, Height = 720;
    const float Fov = 75f, Fps = 30f, MaxS = 240f;
    static Pose? _head;

    public static void Run()
    {
        EditorSettings.enterPlayModeOptionsEnabled = true;
        EditorSettings.enterPlayModeOptions = EnterPlayModeOptions.DisableDomainReload;
        _run = Main(); EditorApplication.update += Tick;
    }
    static void Tick()
    {
        if (EditorApplication.timeSinceStartup < _until) return;
        try
        {
            if (!_run.MoveNext()) { EditorApplication.update -= Tick; EditorApplication.Exit(_fail == 0 ? 0 : 1); }
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(3); }
    }
    static object Wait(double s) { _until = EditorApplication.timeSinceStartup + s; return null; }
    static void Log(string s) => Debug.Log("[Showcase] " + s);

    static IEnumerator Main()
    {
        string dir = Environment.GetEnvironmentVariable("SHOWCASE_DIR") ?? "Temp/showcase";
        string robot = Environment.GetEnvironmentVariable("SHOWCASE_ROBOT") ?? "YUBI_FLOATING";
        if (Directory.Exists(dir)) Directory.Delete(dir, true);
        Directory.CreateDirectory(dir);

        PlayerPrefs.DeleteAll();
        PlayerPrefs.SetString("RosIPAddress", "127.0.0.1");
        PlayerPrefs.SetInt($"RobotModel/{robot}", 1); PlayerPrefs.SetString($"CameraLayout/{robot}", "firstperson");
        PlayerPrefs.Save();
        HudTheme.Reload();

        var profile = AssetDatabase.LoadAssetAtPath<RobotProfile>($"Assets/Robots/{robot}.asset");
        EditorSceneManager.OpenScene("Assets/Scenes/TeleopScene.unity");
        RobotProfile.Selected = profile;
        Object.FindFirstObjectByType<ImageSubscriber>().defaultProfile = profile;
        Object.FindFirstObjectByType<QuestControllerPublisher>().controlRobot = false;   // nothing reaches the rig
        EditorApplication.EnterPlaymode();
        while (!Application.isPlaying) yield return Wait(0.1);
        Object.FindFirstObjectByType<QuestControllerPublisher>().controlRobot = false;
        yield return Wait(2.0);
        var hud = Object.FindFirstObjectByType<TeleopHud>();
        hud.SetRobotModel(true, save: false);
        hud.SetCameraLayout(FirstPersonView.LayoutFirstPerson, save: false);
        TrackingCalibration.Configure(true);   // identity origin: base_footprint = tracking space

        string ns = profile.name.ToLowerInvariant();
        ROSConnection.GetOrCreateInstance().Subscribe<PoseStampedMsg>($"/{ns}/head_camera/pose_target",
            m => _head = new Pose(m.pose.position.From<FLU>(), m.pose.orientation.From<FLU>()));

        FirstPersonView fpv = null; RobotModel model = null;
        double end = EditorApplication.timeSinceStartup + 60;
        while (EditorApplication.timeSinceStartup < end)
        {
            fpv = Object.FindFirstObjectByType<FirstPersonView>();
            model = fpv != null ? fpv.Model : null;
            if (model != null && model.AcceptedTransforms > 0 && fpv.FramesReceived > 0) break;
            yield return Wait(0.25);
        }
        if (model == null || fpv == null || fpv.FramesReceived == 0)
        {
            Log($"FAIL no live rig: model {model != null}, TF {model?.AcceptedTransforms}, frames {fpv?.FramesReceived}, head {_head != null}");
            _fail++; EditorApplication.ExitPlaymode(); yield break;
        }
        var main = Camera.main;
        foreach (var b in main.GetComponents<Behaviour>()) if (b.GetType().Name.Contains("PoseDriver")) b.enabled = false;
        File.WriteAllText(Path.Combine(dir, "ready"), "");
        Log("filming");

        var times = new StringBuilder();
        double t0 = Time.unscaledTimeAsDouble, next = t0;
        int frame = 0;
        string stop = Path.Combine(dir, "stop");
        while (!File.Exists(stop) && Time.unscaledTimeAsDouble - t0 < MaxS)
        {
            if (_head == null) { yield return null; continue; }   // the task script starts the head camera
            var h = _head.Value;
            main.transform.SetLocalPositionAndRotation(h.position, h.rotation);   // tracking space = base_footprint
            yield return null;   // the app's Update/LateUpdate place panels and model for this head
            if (Time.unscaledTimeAsDouble < next) continue;
            next += 1.0 / Fps;
            Film(Path.Combine(dir, $"frame_{frame:D5}.jpg"), main);
            times.AppendLine($"{frame} {DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0:F3}");
            frame++;
        }
        File.WriteAllText(Path.Combine(dir, "times.txt"), times.ToString());
        Log($"{frame} frames");
        EditorApplication.ExitPlaymode();
        while (Application.isPlaying) yield return Wait(0.1);
        PlayerPrefs.DeleteAll(); PlayerPrefs.Save();
    }

    static void Film(string path, Camera main)
    {
        var go = new GameObject("ShowcaseCam");
        var cam = go.AddComponent<Camera>();
        go.transform.SetPositionAndRotation(main.transform.position, main.transform.rotation);
        cam.fieldOfView = Fov; cam.aspect = (float)Width / Height; cam.nearClipPlane = 0.02f; cam.farClipPlane = 200f;
        cam.stereoTargetEye = StereoTargetEyeMask.None;
        cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; cam.cullingMask = main.cullingMask;
        var rt = RenderTexture.GetTemporary(Width, Height, 24);
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(Width, Height, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, Width, Height), 0, 0);
        RenderTexture.active = null;
        File.WriteAllBytes(path, tex.EncodeToJPG(90));
        cam.targetTexture = null; RenderTexture.ReleaseTemporary(rt); Object.DestroyImmediate(go); Object.DestroyImmediate(tex);
    }
}
