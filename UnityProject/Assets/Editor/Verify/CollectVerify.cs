// Verify harness: data collection without a robot (End effector only (YUBI) profile). Offline: the profile, the bar's
// Input (while hand_retarget publishes) and Record / Save / Discard (while a recorder publishes; injected) and the rules behind them. Live (VERIFY_LIVE=1,
// sobits_teleop.launch.py robot_name:=yubi_floating record:=true running): the Input button switches hand_retarget, Record / Save make an
// episode through quest_record_bridge, pictures in $VERIFY_SHOTS/collect.
// Run: tools/verify.sh --suite CollectVerify
using System;
using System.Collections;
using System.IO;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.SobitsInterfaces;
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
    const string Asset = "Assets/Robots/YUBI_FLOATING.asset", En02Asset = "Assets/Robots/EN02_OP_FLOATING.asset";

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
        Check(p != null && p.robotNamespace == "yubi_floating" && p.HasModel && p.modelAtTrackingOrigin && p.cameras.Length == 3
              && p.FirstPersonCamera != null && p.FirstPersonCamera.topicSuffix.StartsWith("head_camera/")
              && p.vlaStatusSuffixes.SequenceEqual(new[] { RosNames.CollectionStatus }),
              $"End effector only (YUBI) profile: ns {p?.robotNamespace}, {p?.cameras.Length} cameras");
        var scene = File.ReadAllText("Assets/Scenes/RobotSelectionScene.unity");
        string guid = AssetDatabase.AssetPathToGUID(Asset);
        Check(scene.Contains(guid), "End effector only (YUBI) is on the robot selection screen");
        var en02 = AssetDatabase.LoadAssetAtPath<RobotProfile>(En02Asset);
        Check(en02 != null && en02.robotNamespace == "en02_op_floating" && en02.HasModel
              && en02.modelAtTrackingOrigin && en02.cameras.Length == 3
              && scene.Contains(AssetDatabase.AssetPathToGUID(En02Asset)),
              $"End effector only (EN02-OP) profile on the selection screen: ns {en02?.robotNamespace}, model {en02?.HasModel}");
    }

    // Offline stand-ins for the right hand_retarget status and the recorder / deploy status.
    static void FeedHand(string input)
    {
        var status = Object.FindFirstObjectByType<HandRetargetStatus>();
        var m = new StringMsg($"{{\"side\":\"right\",\"hand\":\"yubi\",\"backend\":\"rules\",\"mode\":\"\",\"state\":\"tracked\",\"input\":\"{input}\"}}");
        typeof(HandRetargetStatus).GetMethod("OnMessage", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(status, new object[] { m });
    }
    static void FeedStatus(VlaStatusMsg m)
        => typeof(VlaStatus).GetMethod("OnMessage", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(VlaStatus.Latest ?? Object.FindFirstObjectByType<VlaStatus>(), new object[] { m });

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
        if (!Live) { var c = CalibrationChecks(model); while (c.MoveNext()) yield return c.Current; }
        if (!Live) HandModelChecks(model);
        // the bar checks below run in the blocks layout (first person hides the bar)
        var hud = Object.FindFirstObjectByType<TeleopHud>();
        hud.SetCameraLayout(FirstPersonView.LayoutBlocks, save: false);
        yield return Wait(1.0);

        var bar = Object.FindFirstObjectByType<HudBar>();
        var note = bar.GetComponentsInChildren<TextMeshProUGUI>(true).FirstOrDefault(t => t.text == "No recorder running");
        if (!Live)
        {
            Check(!bar.InputShown && !bar.RecordShown && note != null && note.gameObject.activeSelf,
                  $"no hand_retarget / recorder: Input {bar.InputShown}, Record {bar.RecordShown}, note {note?.gameObject.activeSelf}");
            FeedStatus(new VlaStatusMsg { stage = VlaStatusMsg.STAGE_DEPLOY, state = VlaStatusMsg.STATE_STOPPED });
            yield return Wait(0.2);
            Check(!bar.RecordShown, "a deploy node's status does not show the record buttons");
            yield return Wait(VlaStatusRule.StaleS + 0.2);   // an idle recorder never displaces a live deploy status
            FeedHand("controller");
            FeedStatus(new VlaStatusMsg { stage = VlaStatusMsg.STAGE_COLLECTION, state = VlaStatusMsg.STATE_STOPPED, task_set = true });
            yield return Wait(0.2);
            Check(bar.InputShown && bar.RecordShown && !note.gameObject.activeSelf, "hand_retarget + recorder publish: Input and Record shown");
        }
        else
        {
            double w0 = EditorApplication.timeSinceStartup;
            while (EditorApplication.timeSinceStartup - w0 < 15 && !(bar.InputShown && bar.RecordShown)) yield return Wait(0.2);
            Check(bar.InputShown && bar.RecordShown, "live: hand_retarget + recorder publish, Input and Record shown");
        }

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
        Check(LayoutVerifier.Inspect("YUBI_FLOATING", "collect buttons"), "End effector only (YUBI): no overlap, inside +/-45 deg");
        {   // blockColumns 3: one row as on SOBIT HOME, left hand | head | right hand
            var ps = Object.FindFirstObjectByType<ImageSubscriber>().Panels.Where(pp => pp.Visible).OrderBy(pp => pp.transform.localPosition.x).ToList();
            float dy = ps.Count == 3 ? Mathf.Abs(ps[0].transform.localPosition.y - ps[2].transform.localPosition.y) : -1f;
            string order = string.Join(" | ", ps.Select(pp => pp.Config.displayName));
            Check(order == "Left Hand Camera | Head Camera | Right Hand Camera" && dy >= 0f && dy < 0.01f,
                  $"blocks in one row, left to right: {order} (hand rows differ by {dy:F3} m)");
        }
        var collect = publisher.GetComponent<CollectControls>();
        // not chosen yet: the switch shows the node's input (live: its status, offline: the fed controller)
        var nodeStatus = Object.FindFirstObjectByType<HandRetargetStatus>();
        bool nodeHand = Live ? nodeStatus?.Latest(1)?.input == TeleopConventions.InputHand : false;
        string nodeInput = nodeHand ? "Input: Hand" : "Input: Controller";
        Check(collect != null && !collect.Chosen && Label(input) == nodeInput, $"default input: {Label(input)} (node's)");
        if (Live)
        {
            collect.SetInput(TeleopConventions.InputController);   // start the click below from Controller, as offline
            yield return Wait(0.2);
        }
        if (!Live)
        {
            FeedHand("hand");
            yield return Wait(0.2);
            Check(!collect.Chosen && Label(input) == "Input: Hand" && !PlayerPrefs.HasKey("CollectInput_yubi_floating"),
                  $"not chosen: the switch shows hand_retarget's own input ({Label(input)})");
            FeedHand("controller");
            yield return Wait(0.2);
        }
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
                var stamped = StampChecks();
            while (stamped.MoveNext()) yield return stamped.Current;
            if (!string.IsNullOrEmpty(profile.FirstPersonCamera?.stereoRightSuffix))   // no floating rig streams stereo yet
            {
                var stereo = StereoChecks();
                while (stereo.MoveNext()) yield return stereo.Current;
            }
        }

        EditorApplication.ExitPlaymode();
        while (Application.isPlaying) yield return Wait(0.1);
    }

    // Stereo (a profile with stereoRightSuffix): both eyes stream, the right image one baseline right of the left, each
    // eye sees its own (the shader's _HudEyeOverride stands in for the eye: the editor renders mono).
    static IEnumerator StereoChecks()
    {
        var fpv = Object.FindFirstObjectByType<FirstPersonView>();
        int r0 = fpv.RightFrames;
        yield return Wait(2.0);
        Check(fpv.StereoActive && fpv.RightFrames - r0 > 30, $"live: stereo on, right eye {fpv.RightFrames - r0} frames in 2 s");
        if (!fpv.StereoActive) yield break;
        var left = fpv.Card.View.rectTransform; var right = fpv.RightView.rectTransform;
        Vector3 d = right.TransformPoint(right.rect.center) - left.TransformPoint(left.rect.center);
        float along = Vector3.Dot(d, fpv.Card.Rect.right), across = (d - along * fpv.Card.Rect.right).magnitude;
        Check(Mathf.Abs(along - 0.063f) < 0.002f && across < 0.002f, $"live: right image {along * 1000f:F1} mm right of the left ({across * 1000f:F1} mm off)");
        Check(fpv.Card.View.material.GetFloat("_Eye") == 1f && fpv.RightView.material.GetFloat("_Eye") == 2f, "live: left image to the left eye, right to the right");
        var cam = Object.FindFirstObjectByType<RobotModel>().Frame("head_camera_link");
        for (int eye = 1; eye <= 2; eye++)
        {
            Shader.SetGlobalFloat(FirstPersonView.EyeOverrideId, eye);
            // render from that eye: baseline/2 to its side of the camera frame
            var pos = cam.position + cam.right * (eye == 1 ? -0.0315f : 0.0315f);
            ShotFrom(eye == 1 ? "collect_stereo_left" : "collect_stereo_right", pos, cam.rotation, 90f);
        }
        Shader.SetGlobalFloat(FirstPersonView.EyeOverrideId, 0f);
    }

    // World-stable image and view delay. The editor has no headset: the head follows the fake app's published
    // headset pose (hmd_odom) on arrival, as the real headset's would, and the sim head follows it.
    static IEnumerator StampChecks()
    {
        var fpv = Object.FindFirstObjectByType<FirstPersonView>();
        var head = new GameObject("Verify Head").transform;
        head.SetParent(fpv.transform.parent, false);
        FirstPersonView.HeadOverride = head;
        var headYaw = new List<(double t, float yaw)>();
        var probe = new GameObject("Verify Card Probe").AddComponent<CardProbe>();
        probe.fpv = fpv;
        ROSConnection.GetOrCreateInstance().Subscribe<TFMessageMsg>(RosNames.Tf, msg =>
        {
            if (head == null || msg?.transforms == null) return;
            foreach (var t in msg.transforms)
                if (t.child_frame_id == TeleopConventions.Hmd)
                {
                    head.localPosition = t.transform.translation.From<FLU>();   // the app sends FLU (To<FLU>)
                    head.localRotation = t.transform.rotation.From<FLU>();
                    headYaw.Add((Time.unscaledTimeAsDouble, Yaw(head.forward)));
                }
        });
        int m0 = fpv.StampMatched, f0 = fpv.StampFallbacks;
        var lags = new List<double>();
        var steps = new List<float>();
        Quaternion prevCard = fpv.Card.Rect.rotation;
        for (int i = 0; i < 120; i++)   // 12 s: one and a half look cycles of the fake app
        {
            yield return Wait(0.1);
            lags.Add(fpv.LastStampLagS);
            steps.Add(Quaternion.Angle(prevCard, fpv.Card.Rect.rotation));
            prevCard = fpv.Card.Rect.rotation;
            if (i == 30 || i == 50) ShotFrom($"collect_stamped_live_{i}", head.position, head.rotation, 90f);
        }
        int matched = fpv.StampMatched - m0, fallbacks = fpv.StampFallbacks - f0;
        Check(matched > 50 && fallbacks <= matched / 10,
              $"live: frames placed at their stamp's camera pose ({matched} matched, {fallbacks} fallbacks)");
        lags.Sort();
        double medianLag = lags[lags.Count / 2];
        Check(Math.Abs(medianLag) < 0.5, $"live: frame stamps within the /tf history (median frame - newest pose {medianLag * 1000:F0} ms)");
        Check(steps.Max() > 0.2f, $"live: the image card turns with the frames (largest 0.1 s step {steps.Max():F1} deg)");
        float xcorr = LagMs(headYaw, probe.yaw);
        Debug.Log($"[Verify]     cross-correlation head yaw -> image card yaw: {xcorr:F0} ms ({headYaw.Count} head, {probe.yaw.Count} card samples)");
        Object.Destroy(probe.gameObject);
        float delay = FirstPersonView.ViewDelayMs;
        Check(FirstPersonView.DelaySamples >= 5 && delay > 0f && Mathf.Abs(delay - xcorr) < 50f,
              $"live: view delay {delay:F0} ms ({FirstPersonView.DelaySamples} fits, rms {FirstPersonView.LastFitDeg:F1} deg), cross-correlation {xcorr:F0} ms");
        Debug.Log($"[Verify]     view delay {delay:F0} ms, stamp lag median {medianLag * 1000:F0} ms, compressed {ImageSubscriber.Compressed}");
        if (System.Environment.GetEnvironmentVariable("VERIFY_CLIP") == "1")
        {
            // demo frames: both eyes from the moving headset (ffmpeg -> side-by-side mp4); slows the editor
            Directory.CreateDirectory(Path.Combine(ShotDir, "camera_frames"));
            for (int i = 0; i < 120; i++)
            {
                for (int eye = 1; eye <= 2; eye++)
                {
                    Shader.SetGlobalFloat(FirstPersonView.EyeOverrideId, eye);
                    ShotFrom($"camera_frames/{(eye == 1 ? "l" : "r")}{i:000}", head.position + head.right * (eye == 1 ? -0.0315f : 0.0315f), head.rotation, 90f);
                }
                yield return Wait(0.1);
            }
            Shader.SetGlobalFloat(FirstPersonView.EyeOverrideId, 0f);
        }
        FirstPersonView.HeadOverride = null;
        Object.Destroy(head.gameObject);
    }

    static float Yaw(Vector3 f) => Mathf.Atan2(f.x, f.z) * Mathf.Rad2Deg;

    // Records the card's yaw each frame it moves (after FirstPersonView placed it).
    [DefaultExecutionOrder(300)]
    class CardProbe : MonoBehaviour
    {
        public FirstPersonView fpv;
        public readonly List<(double t, float yaw)> yaw = new List<(double, float)>();
        int _last = -1;
        void LateUpdate()
        {
            if (fpv == null || fpv.Card == null || fpv.StampMatched == _last) return;
            _last = fpv.StampMatched;
            yaw.Add((Time.unscaledTimeAsDouble, Yaw(fpv.Card.Rect.forward)));
        }
    }

    // Lag (ms) that best aligns b to a (b(t) ~ a(t - lag)), by least squares over 0..1000 ms in 5 ms steps.
    static float LagMs(List<(double t, float yaw)> a, List<(double t, float yaw)> b)
    {
        if (a.Count < 10 || b.Count < 10) return -1f;
        float best = -1f; double bestErr = double.MaxValue;
        for (int ms = 0; ms <= 1000; ms += 5)
        {
            double err = 0; int n = 0; int j = 0;
            foreach (var s in b)
            {
                double t = s.t - ms / 1000.0;
                while (j < a.Count - 2 && a[j + 1].t < t) j++;
                if (t < a[0].t || t > a[a.Count - 1].t) continue;
                var p = a[j]; var q = a[j + 1];
                double u = q.t > p.t ? (t - p.t) / (q.t - p.t) : 0;
                double v = p.yaw + (q.yaw - p.yaw) * u;
                err += (s.yaw - v) * (s.yaw - v); n++;
            }
            if (n > 20 && err / n < bestErr) { bestErr = err / n; best = ms; }
        }
        return best;
    }

    // Default view and the model placement: base_footprint is the tracking origin, so a gripper driven to
    // (0.4, -0.2, 0.9) m (ROS) is drawn at that point of the tracking space.
    static RobotModel ModelChecks()
    {
        var model = Object.FindFirstObjectByType<RobotModel>();
        var fpv = Object.FindFirstObjectByType<FirstPersonView>();
        Check(model != null && fpv != null && GameObject.Find("HUD Bar") == null, "default view: model on, first person (bar hidden)");
        if (model == null) return null;
        var at = TrackingCalibration.ToWorld(TrackingCalibration.Origin);
        Check(TrackingCalibration.Enabled && TrackingCalibration.Count >= 1 && Vector3.Distance(model.Root.position, at.position) < 1e-4f
              && Quaternion.Angle(model.Root.rotation, at.rotation) < 0.01f,
              $"recentred at scene start: model root at the operator's spot (#{TrackingCalibration.Count})");
        FeedTf(model, new TFMessageMsg(new[]
        {
            Tf("base_footprint", "right_mount_link", 0.4, -0.2, 0.9),   // the drives' base_footprint -> root
            Tf("base_footprint", "left_mount_link", 0.4, 0.2, 0.9),
        }));
        return model;
    }

    // The operator's hand models see-through over the grippers: default half for the End effector only profiles, the bar's steps, kept per
    // robot, the original hand material back at 0. Pictures: the left hand mesh (bind pose, no tracking in the editor)
    // placed on the left gripper at 25 / 50 / 100 %.
    static void HandModelChecks(RobotModel model)
    {
        var hud = Object.FindFirstObjectByType<TeleopHud>();
        var fade = hud.HandFade;
        Check(Mathf.Approximately(hud.HandOpacity, 0.5f) && fade.Count > 0 && Mathf.Abs(fade.HandAlpha() - 0.5f) < 1e-3f,
              $"hand models at the default 50 % ({fade.Count} renderers, hand alpha {fade.HandAlpha():F2})");
        hud.SetHandOpacity(HandModelFade.Next(hud.HandOpacity));
        Check(Mathf.Abs(fade.HandAlpha() - 0.75f) < 1e-3f && Mathf.Approximately(PlayerPrefs.GetFloat("v2/robot/YUBI_FLOATING/HandOpacity", -1f), 0.75f),
              $"Hands step -> {HandModelFade.Label(hud.HandOpacity)}, kept per robot");
        var modality = Object.FindFirstObjectByType<UnityEngine.XR.Interaction.Toolkit.Inputs.XRInputModalityManager>();
        var mesh = modality.leftHand.GetComponentInChildren<UnityEngine.XR.Hands.XRHandMeshController>(true).handMeshRenderer;
        hud.SetHandOpacity(0f);
        int hiddenOff = hud.HiddenVisualCount;
        bool original = fade.Count == 0 && mesh.sharedMaterials.Any(m => m != null && m.name.StartsWith("Unity_Hand"));
        hud.SetHandOpacity(0.5f);   // both counts from a fresh scan: only the hand / controller models differ
        Check(original && hiddenOff - hud.HiddenVisualCount == fade.Meshes.Count,
              $"off: original hand material back and the models hidden with the bar ({hiddenOff} hidden; at 50 % {hud.HiddenVisualCount}, {fade.Meshes.Count} models kept)");
        var z = model.Frame("left_mount_link");
        var eye = model.Root.TransformPoint(new Vector3(-0.1f, 1.3f, 0.02f));
        var visual = mesh.transform.parent;
        bool active = modality.leftHand.activeSelf;
        var driver = mesh.GetComponentInParent<UnityEngine.XR.Hands.XRHandMeshController>(true);
        Transform Bone(string n) => visual.GetComponentsInChildren<Transform>(true).First(t => t.name == n);
        foreach (var o in new[] { 0.25f, 0.5f, 1f })
        {
            hud.SetHandOpacity(o);
            modality.leftHand.SetActive(true);
            driver.enabled = false;
            mesh.enabled = true;
            // palm down 4 cm over the gripper, fingers forward, thumb side to the right (a left hand)
            Vector3 f0 = Bone("L_MiddleTip").position - Bone("L_Wrist").position;
            Vector3 r0 = Bone("L_IndexProximal").position - Bone("L_LittleProximal").position;
            Vector3 f = model.Root.forward, r = model.Root.right;
            visual.rotation = Quaternion.LookRotation(f, Vector3.Cross(f, r)) * Quaternion.Inverse(Quaternion.LookRotation(f0, Vector3.Cross(f0, r0)))
                              * visual.rotation;
            visual.position += z.position + model.Root.up * 0.04f - Bone("L_Palm").position;
            ShotFrom($"collect_hand_model_{Mathf.RoundToInt(o * 100)}", eye, Quaternion.LookRotation(z.position - eye, Vector3.up), 40f);
        }
        modality.leftHand.SetActive(active);
        driver.enabled = true;
        hud.SetHandOpacity(0.5f);
    }

    // After FeedPoses and a frame (RobotModel applies /tf in LateUpdate).
    static void PoseChecks(RobotModel model)
    {
        if (model == null) return;
        var z = model.Frame("right_mount_link");
        var want = model.Root.TransformPoint(new Vector3(0.2f, 0.9f, 0.4f));
        Check(z != null && Vector3.Distance(z.position, want) < 1e-3f, $"right gripper drawn at the commanded pose ({z?.position}, want {want})");
        var pips = Object.FindFirstObjectByType<HandCamPip>();
        Check(pips != null, "wrist cameras as small cards next to the grippers");
        // as the operator sees it: eyes 1.35 m up, 0.25 m behind the origin, looking at the grippers
        var eye = model.Root.TransformPoint(new Vector3(0f, 1.35f, -0.25f));
        var at = model.Root.TransformPoint(new Vector3(0f, 0.9f, 0.4f));
        ShotFrom("collect_ee_offline", eye, Quaternion.LookRotation(at - eye, Vector3.up), 80f);
    }

    // The Meta button long-press (trackingOriginUpdated, fired here as the subsystem would) and the bar's Recenter: the
    // operator's spot becomes base_footprint for every pose sent, and the model follows. Robots keep the tracking space.
    static IEnumerator CalibrationChecks(RobotModel model)
    {
        var calib = Object.FindFirstObjectByType<TrackingCalibration>();
        Check(calib != null, "tracking calibration on the floating rig");
        if (calib == null || model == null) yield break;
        var space = Camera.main.transform.parent;
        var head = new GameObject("Verify head").transform;
        Pose Place(Vector3 p, float yaw, float pitch)
        {
            var q = Quaternion.Euler(pitch, yaw, 0f);
            head.SetPositionAndRotation(space.TransformPoint(p), space.rotation * q);
            return new Pose(p, q);
        }
        FirstPersonView.HeadOverride = head;
        int n = TrackingCalibration.Count;
        var h = Place(new Vector3(1.0f, 1.6f, 0.5f), 90f, 20f);   // standing elsewhere, turned right, looking down
        typeof(TrackingCalibration).GetMethod("OnTrackingOriginUpdated", BindingFlags.Instance | BindingFlags.NonPublic)
            .Invoke(calib, new object[] { null });
        yield return Wait(0.3);
        var o = TrackingCalibration.Origin;
        Check(TrackingCalibration.Count == n + 1 && Vector3.Distance(o.position, new Vector3(1.0f, 0f, 0.5f)) < 1e-4f
              && Mathf.Abs(Mathf.DeltaAngle(o.rotation.eulerAngles.y, 90f)) < 0.01f,
              $"Meta long-press: base_footprint at the head over the floor, its yaw ({o.position}, yaw {o.rotation.eulerAngles.y:F1})");
        var hh = TrackingCalibration.Apply(h);
        var hand = TrackingCalibration.Apply(new Pose(h.position + Quaternion.Euler(0f, 90f, 0f) * new Vector3(0.2f, -0.5f, 0.4f), h.rotation));
        Check(Vector3.Distance(hh.position, new Vector3(0f, 1.6f, 0f)) < 1e-4f && Mathf.Abs(Mathf.DeltaAngle(hh.rotation.eulerAngles.y, 0f)) < 0.01f
              && Vector3.Distance(hand.position, new Vector3(0.2f, 1.1f, 0.4f)) < 1e-4f,
              $"poses sent from the operator's spot: head {hh.position}, a hand ahead {hand.position}");
        var at = TrackingCalibration.ToWorld(o);
        Check(Vector3.Distance(model.Root.position, at.position) < 1e-4f && Quaternion.Angle(model.Root.rotation, at.rotation) < 0.01f,
              "the model follows the recenter");
        Place(new Vector3(-0.5f, 1.5f, 0f), -30f, 0f);
        Object.FindFirstObjectByType<TeleopHud>().Recenter();
        yield return Wait(0.3);
        Check(TrackingCalibration.Count == n + 2 && Vector3.Distance(TrackingCalibration.Origin.position, new Vector3(-0.5f, 0f, 0f)) < 1e-4f,
              $"the bar's Recenter does the same ({TrackingCalibration.Origin.position})");
        FirstPersonView.HeadOverride = null;
        Object.Destroy(head.gameObject);
        TrackingCalibration.Request();
        yield return Wait(0.3);
    }

    static TransformStampedMsg Tf(string parent, string child, double x, double y, double z)
        => new TransformStampedMsg(new HeaderMsg(new TimeMsg(), parent), child,
                                   new TransformMsg(new Vector3Msg(x, y, z), new QuaternionMsg(0, 0, 0, 1)));
    static void FeedTf(RobotModel model, TFMessageMsg msg)
        => typeof(RobotModel).GetMethod("OnTf", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(model, new object[] { msg });

    // Needs sobits_teleop.launch.py robot_name:=yubi_floating record:=true (endpoint on 127.0.0.1, recorder, quest_record_bridge).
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
