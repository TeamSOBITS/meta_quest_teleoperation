// Verify harness: data collection without a robot (YUBI (sim) profile, RobotProfile.collectControls). Offline: the
// profile, the bar's Input / Record / Save / Discard buttons (no overlap) and the rules behind them. Live (VERIFY_LIVE=1,
// sobits_teleop floating_collect.launch.py running): the Input button switches hand_retarget, Record / Save make an
// episode through quest_record_bridge, pictures in $VERIFY_SHOTS/collect.
// Run: tools/verify.sh --suite CollectVerify
using System;
using System.Collections;
using System.IO;
using System.Linq;
using System.Reflection;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using TMPro;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.UI;
using Object = UnityEngine.Object;

public static class CollectVerify
{
    static IEnumerator _run; static double _until; static int _fail, _pass;
    const string Asset = "Assets/Robots/YUBI_FLOATING.asset";

    static bool Live => Environment.GetEnvironmentVariable("VERIFY_LIVE") == "1";

    static string ShotDir
    {
        get
        {
            string d = Path.Combine(Environment.GetEnvironmentVariable("VERIFY_SHOTS") ?? "Temp/verify_shots", "collect");
            Directory.CreateDirectory(d);
            return d;
        }
    }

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
            if (!_run.MoveNext())
            {
                EditorApplication.update -= Tick;
                Debug.Log(_fail == 0 ? $"[Verify] ALL COLLECT CHECKS PASSED ({_pass})" : $"[Verify] {_fail} COLLECT CHECK(S) FAILED");
                EditorApplication.Exit(_fail == 0 ? 0 : 1);
            }
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(3); }
    }
    static object Wait(double s) { _until = EditorApplication.timeSinceStartup + s; return null; }
    static void Check(bool ok, string what) { if (ok) _pass++; else _fail++; Debug.Log("[Verify] " + (ok ? "PASS " : "FAIL ") + what); }

    static void StaticChecks()
    {
        Check(CollectControls.RecordCommand(VlaStatusRule.Look.Idle) == "record" && CollectControls.RecordCommand(VlaStatusRule.Look.Hidden) == "record"
              && CollectControls.RecordCommand(VlaStatusRule.Look.Recording) == "pause" && CollectControls.RecordCommand(VlaStatusRule.Look.Paused) == "resume",
              "record button: record when stopped, pause while recording, resume while paused");
        Check(TeleopConventions.IsOwnTopic("/yubi_floating/quest/teleop_input") && TeleopConventions.IsOwnTopic("/yubi_floating/quest/record")
              && TeleopConventions.IsOwnTopic("/yubi_floating/quest/hand/left/joints") && !TeleopConventions.IsOwnTopic("/yubi_floating/joy"),
              "the app's own topics are not robot topics");
        var y = new HandRetargetStatus.Data { hand = "yubi", backend = "rules", mode = "default", input = "controller" };
        var h = new HandRetargetStatus.Data { hand = "yubi", backend = "rules", mode = "default", input = "hand" };
        Check(HandStatusRule.Detail(y) == "yubi · controller" && HandStatusRule.Detail(h) == "yubi · rules",
              $"HAND strip detail shows the input: '{HandStatusRule.Detail(y)}', '{HandStatusRule.Detail(h)}'");

        var p = AssetDatabase.LoadAssetAtPath<RobotProfile>(Asset);
        Check(p != null && p.collectControls && p.robotNamespace == "yubi_floating" && p.HasModel && p.modelAtTrackingOrigin && p.cameras.Length == 3
              && p.FirstPersonCamera != null && p.FirstPersonCamera.topicSuffix.StartsWith("head_camera/")
              && p.vlaStatusSuffixes.SequenceEqual(new[] { RosNames.CollectionStatus }),
              $"YUBI (sim) profile: ns {p?.robotNamespace}, {p?.cameras.Length} cameras, collect {p?.collectControls}");
        var scene = File.ReadAllText("Assets/Scenes/RobotSelectionScene.unity");
        string guid = AssetDatabase.AssetPathToGUID(Asset);
        Check(scene.Contains(guid), "YUBI (sim) is on the robot selection screen");
    }

    static Button ButtonStarting(string text)
    {
        var bar = GameObject.Find("HUD Bar");
        var label = bar != null ? bar.GetComponentsInChildren<TextMeshProUGUI>(true).FirstOrDefault(t => t.text.StartsWith(text)) : null;
        return label != null ? label.GetComponentInParent<Button>() : null;
    }
    static string Label(Button b) => b != null ? b.GetComponentInChildren<TextMeshProUGUI>().text : "(none)";

    static IEnumerator Main()
    {
        PlayerPrefs.DeleteAll();
        PlayerPrefs.SetString("RosIPAddress", Live ? "127.0.0.1" : "127.0.0.2");   // offline: never reach an endpoint
        PlayerPrefs.Save();
        HudTheme.Reload();
        StaticChecks();

        var profile = AssetDatabase.LoadAssetAtPath<RobotProfile>(Asset);
        EditorSceneManager.OpenScene("Assets/Scenes/TeleopScene.unity");
        // The first play mode entry may still reload the domain (Selected lost): set the scene's default too.
        RobotProfile.Selected = profile;
        Object.FindFirstObjectByType<ImageSubscriber>().defaultProfile = profile;
        EditorApplication.EnterPlaymode();
        while (!Application.isPlaying) yield return Wait(0.1);
        var publisher = Object.FindFirstObjectByType<QuestControllerPublisher>();
        publisher.controlRobot = Live;
        yield return Wait(3.0);

        var model = ModelChecks();
        yield return Wait(0.3);
        if (!Live) PoseChecks(model);   // live, the sim's /tf moves the grippers
        // the bar checks below run in the blocks layout (first person hides the bar)
        var hud = Object.FindFirstObjectByType<TeleopHud>();
        hud.SetCameraLayout(FirstPersonView.LayoutBlocks, save: false);
        yield return Wait(1.0);

        var input = ButtonStarting("Input:");
        var record = ButtonStarting("● Record");
        var save = ButtonStarting("Save");
        var discard = ButtonStarting("Discard");
        Check(input != null && record != null && save != null && discard != null,
              $"bar buttons: {Label(input)} | {Label(record)} | {Label(save)} | {Label(discard)}");
        if (input == null)
        {
            var bars = Object.FindObjectsByType<HudBar>(FindObjectsInactive.Include, FindObjectsSortMode.None);
            Debug.Log($"[Verify]     {bars.Length} bars; images profile {Object.FindFirstObjectByType<ImageSubscriber>()?.Profile?.name}: "
                      + string.Join(" | ", bars.SelectMany(b => b.GetComponentsInChildren<TextMeshProUGUI>(true)).Select(t => t.text)));
            EditorApplication.ExitPlaymode();
            yield break;
        }
        Check(save != null && !save.interactable && discard != null && !discard.interactable, "Save / Discard disabled with no episode");
        Check(LayoutVerifier.Inspect("YUBI_FLOATING", "collect buttons"), "YUBI (sim): no overlap, inside +/-45 deg");
        var collect = publisher.GetComponent<CollectControls>();
        Check(collect != null && Label(input) == "Input: Controller", $"default input: {Label(input)}");
        input?.onClick.Invoke();
        yield return Wait(0.2);
        Check(collect.HandInput && Label(input) == "Input: Hand" && PlayerPrefs.GetString("CollectInput_yubi_floating") == "hand",
              $"Input button -> {Label(input)} (kept per robot)");
        Shot("collect_bar_offline", 75f);

        if (Live)
        {
            var live = LiveChecks(collect, input, record, save);   // Tick drives one level: step it here
            while (live.MoveNext()) yield return live.Current;
            hud.SetCameraLayout(FirstPersonView.LayoutFirstPerson, save: false);
            yield return Wait(3.0);
            model = Object.FindFirstObjectByType<RobotModel>();
            var cam = model != null ? model.Frame("head_camera_link") : null;
            Check(cam != null && cam.position.y > 1.0f, $"live: sim head camera above the table ({(cam != null ? cam.position.y : 0f):F2} m)");
            if (cam != null) ShotFrom("collect_ee_firstperson_live", cam.position, cam.rotation, 90f);
        }

        EditorApplication.ExitPlaymode();
        while (Application.isPlaying) yield return Wait(0.1);
    }

    // Default view and the model placement: base_footprint is the tracking origin, so a gripper driven to
    // (0.4, -0.2, 0.9) m (ROS) is drawn at that point of the tracking space.
    static RobotModel ModelChecks()
    {
        var model = Object.FindFirstObjectByType<RobotModel>();
        var fpv = Object.FindFirstObjectByType<FirstPersonView>();
        Check(model != null && fpv != null && GameObject.Find("HUD Bar") == null, "default view: model on, first person (bar hidden)");
        if (model == null) return null;
        Check(model.Root.localPosition == Vector3.zero && model.Root.localRotation == Quaternion.identity,
              "model root at the tracking origin (no recenter)");
        FeedTf(model, new TFMessageMsg(new[]
        {
            Tf("base_footprint", "right_float_x_link", 0.4, 0, 0), Tf("right_float_x_link", "right_float_y_link", 0, -0.2, 0),
            Tf("right_float_y_link", "right_float_z_link", 0, 0, 0.9),
            Tf("base_footprint", "left_float_x_link", 0.4, 0, 0), Tf("left_float_x_link", "left_float_y_link", 0, 0.2, 0),
            Tf("left_float_y_link", "left_float_z_link", 0, 0, 0.9),
        }));
        return model;
    }

    // After FeedPoses and a frame (RobotModel applies /tf in LateUpdate).
    static void PoseChecks(RobotModel model)
    {
        if (model == null) return;
        var z = model.Frame("right_float_z_link");
        var want = model.Root.TransformPoint(new Vector3(0.2f, 0.9f, 0.4f));
        Check(z != null && Vector3.Distance(z.position, want) < 1e-3f, $"right gripper drawn at the commanded pose ({z?.position}, want {want})");
        var pips = Object.FindFirstObjectByType<HandCamPip>();
        Check(pips != null, "wrist cameras as small cards next to the grippers");
        // as the operator sees it: eyes 1.35 m up, 0.25 m behind the origin, looking at the grippers
        var eye = model.Root.TransformPoint(new Vector3(0f, 1.35f, -0.25f));
        var at = model.Root.TransformPoint(new Vector3(0f, 0.9f, 0.4f));
        ShotFrom("collect_ee_offline", eye, Quaternion.LookRotation(at - eye, Vector3.up), 80f);
    }

    static TransformStampedMsg Tf(string parent, string child, double x, double y, double z)
        => new TransformStampedMsg(new HeaderMsg(new TimeMsg(), parent), child,
                                   new TransformMsg(new Vector3Msg(x, y, z), new QuaternionMsg(0, 0, 0, 1)));
    static void FeedTf(RobotModel model, TFMessageMsg msg)
        => typeof(RobotModel).GetMethod("OnTf", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(model, new object[] { msg });

    // Needs floating_collect.launch.py (endpoint on 127.0.0.1, recorder, quest_record_bridge).
    static IEnumerator LiveChecks(CollectControls collect, Button input, Button record, Button save)
    {
        var status = Object.FindFirstObjectByType<HandRetargetStatus>();
        Check(status != null, "hand_retarget status subscriber");
        double t0 = EditorApplication.timeSinceStartup;
        while (EditorApplication.timeSinceStartup - t0 < 15 && (status == null || !status.Available(1))) yield return Wait(0.2);
        Check(status != null && status.Available(1), "right hand_retarget status arrives");
        string In() => status?.Latest(1)?.input ?? "";

        // the app is on Hand from the offline part: hand_retarget follows within the 1 s repeat
        t0 = EditorApplication.timeSinceStartup;
        while (EditorApplication.timeSinceStartup - t0 < 5 && In() != "hand") yield return Wait(0.2);
        Check(In() == "hand", $"hand_retarget input after the app's Hand: {In()}");
        input.onClick.Invoke();
        t0 = EditorApplication.timeSinceStartup;
        while (EditorApplication.timeSinceStartup - t0 < 5 && In() != "controller") yield return Wait(0.2);
        Check(In() == "controller", $"Input button -> hand_retarget input {In()}");

        VlaStatusRule.Look Look() => VlaStatus.Latest != null ? VlaStatus.Latest.Look : VlaStatusRule.Look.Hidden;
        t0 = EditorApplication.timeSinceStartup;
        while (EditorApplication.timeSinceStartup - t0 < 10 && Look() != VlaStatusRule.Look.Idle) yield return Wait(0.2);
        Check(Look() == VlaStatusRule.Look.Idle && VlaStatus.Latest.TaskSet, $"recorder idle with the bridge's task: {Look()}");

        record.onClick.Invoke();
        t0 = EditorApplication.timeSinceStartup;
        while (EditorApplication.timeSinceStartup - t0 < 8 && Look() != VlaStatusRule.Look.Recording) yield return Wait(0.2);
        yield return Wait(0.3);
        Check(Look() == VlaStatusRule.Look.Recording && Label(record) == "Pause" && save.interactable,
              $"Record -> {Look()}, button '{Label(record)}', Save enabled {save.interactable}");
        yield return Wait(3.0);
        Shot("collect_recording_live", 75f);

        save.onClick.Invoke();
        t0 = EditorApplication.timeSinceStartup;
        while (EditorApplication.timeSinceStartup - t0 < 15 && Look() != VlaStatusRule.Look.Idle) yield return Wait(0.2);
        yield return Wait(0.3);
        Check(Look() == VlaStatusRule.Look.Idle && Label(record) == "● Record" && !save.interactable,
              $"Save -> {Look()} (episode saved), button '{Label(record)}'");
        Shot("collect_saved_live", 75f);
    }

    // Render from the head (the headset camera) with the main camera's background.
    static void Shot(string name, float fov) => ShotFrom(name, Camera.main.transform.position, Camera.main.transform.rotation, fov);

    static void ShotFrom(string name, Vector3 pos, Quaternion rot, float fov)
    {
        var go = new GameObject("VerifyCam");
        var cam = go.AddComponent<Camera>();
        go.transform.SetPositionAndRotation(pos, rot);
        cam.fieldOfView = fov; cam.aspect = 1.6f; cam.nearClipPlane = 0.05f; cam.farClipPlane = 200f;
        cam.stereoTargetEye = StereoTargetEyeMask.None;
        cam.clearFlags = Camera.main.clearFlags; cam.backgroundColor = Camera.main.backgroundColor;
        var rt = new RenderTexture(1600, 1000, 24);
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
        tex.Apply();
        RenderTexture.active = null;
        File.WriteAllBytes(Path.Combine(ShotDir, name + ".png"), tex.EncodeToPNG());
        cam.targetTexture = null; Object.DestroyImmediate(rt); Object.DestroyImmediate(go); Object.DestroyImmediate(tex);
        Debug.Log($"[Verify]     screenshot {name}.png");
    }
}
