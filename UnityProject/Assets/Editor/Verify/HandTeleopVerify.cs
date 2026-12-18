// Verify harness: Quest hand teleop display. Model hand variants (EN02-OP / YUBI switch on /tf, shared frames pinned),
// the status strip HAND group (hand_retarget status) and the hand ghost (synthetic hand through HandGhost.DebugSource),
// with pictures in $VERIFY_SHOTS/hand. No sim needed (the ROS IP is isolated).
// Run: tools/verify.sh --suite HandTeleopVerify (after rebuilding SOBIT_HOME.prefab: UrdfModelBuilder.BuildSobitHome)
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
using Object = UnityEngine.Object;

public static class HandTeleopVerify
{
    static IEnumerator _run; static double _until; static int _fail, _pass;
    static float _grip = 0.3f;

    static string ShotDir
    {
        get
        {
            string d = Path.Combine(Environment.GetEnvironmentVariable("VERIFY_SHOTS") ?? "Temp/verify_shots", "hand");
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
                Debug.Log(_fail == 0 ? $"[Verify] ALL HAND TELEOP CHECKS PASSED ({_pass})" : $"[Verify] {_fail} HAND TELEOP CHECK(S) FAILED");
                EditorApplication.Exit(_fail == 0 ? 0 : 1);
            }
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(3); }
    }
    static object Wait(double s) { _until = EditorApplication.timeSinceStartup + s; return null; }
    static void Check(bool ok, string what) { if (ok) _pass++; else _fail++; Debug.Log("[Verify] " + (ok ? "PASS " : "FAIL ") + what); }

    static void StaticChecks()
    {
        var (fwd, _) = FloatingLocomotion.Step(new Vector2(0f, 1f), 0f, Vector2.zero, 0f, 1f);
        var (_, turn) = FloatingLocomotion.Step(Vector2.zero, 0f, new Vector2(1f, 0f), 0f, 1f);
        var (held, heldYaw) = FloatingLocomotion.Step(new Vector2(0f, 1f), 1f, new Vector2(1f, 0f), 1f, 1f);
        var (dead, _) = FloatingLocomotion.Step(new Vector2(0.1f, 0f), 0f, Vector2.zero, 0f, 1f);
        Check((fwd - new Vector3(0f, 0f, FloatingLocomotion.SpeedMps)).magnitude < 1e-4f && Mathf.Abs(turn - FloatingLocomotion.TurnDegPs) < 1e-3f
              && held == Vector3.zero && heldYaw == 0f && dead == Vector3.zero,
              $"FloatingLocomotion.Step: left stick forward {fwd}, right stick right turns {turn} deg/s, trigger held / deadzone stop");
        TrackingCalibration.Configure(true);
        TrackingCalibration.Move(new Vector3(0f, 0f, 1f), 90f);
        var moved = TrackingCalibration.Apply(new Pose(Vector3.zero, Quaternion.identity));
        TrackingCalibration.Configure(false);
        Check((moved.position - new Vector3(0f, 0f, 1f)).magnitude < 1e-4f && Quaternion.Angle(moved.rotation, Quaternion.Euler(0f, 90f, 0f)) < 0.01f,
              $"TrackingCalibration.Move: 1 m forward + 90 deg right puts the spot at {moved.position}, yaw {moved.rotation.eulerAngles.y:F1}");
        Check(HandStatusRule.Label(0, HandStatusRule.Tracked) == "L tracking" && HandStatusRule.Label(1, HandStatusRule.Lost) == "R HOLD"
              && HandStatusRule.Label(1, HandStatusRule.Waiting) == "R no hand", "HandStatusRule.Label tracking / HOLD / no hand");
        var d = new HandRetargetStatus.Data { hand = "en02_op", backend = "dex", mode = "3finger", state = "tracked" };
        var y = new HandRetargetStatus.Data { hand = "yubi", backend = "rules", mode = "", state = "lost" };
        Check(HandStatusRule.Detail(d) == "3finger · dex" && HandStatusRule.Detail(y) == "yubi · rules",
              $"HandStatusRule.Detail '{HandStatusRule.Detail(d)}', '{HandStatusRule.Detail(y)}'");
        Check(HandStatusRule.Text(HandStatusRule.Lost) == HudTheme.Warn && HandStatusRule.Dot(HandStatusRule.Tracked) == HudTheme.Good,
              "HandStatusRule colours: HOLD warn, tracked dot good");
        var poses = Synthetic(0, 0.5f);
        var world = new Vector3[HandGhostRule.JointCount];
        var anchor = new Vector3(1f, 2f, 3f);
        var rot = Quaternion.Euler(0f, 90f, 0f);
        HandGhostRule.Place(poses, rot, anchor, world);
        float bone = Vector3.Distance(poses[6].position, poses[10].position), placed = Vector3.Distance(world[6], world[10]);
        Check(world[HandGhostRule.Palm] == anchor && Mathf.Abs(bone - placed) < 1e-5f,
              $"HandGhostRule.Place: palm on the anchor, lengths kept ({bone:F3} / {placed:F3} m)");
    }

    // A synthetic XR Hands hand in XR Origin space: palm down, fingers forward (+z), curled by grip 0..1.
    static Pose[] Synthetic(int side, float grip)
    {
        var p = new Pose[HandGhostRule.JointCount];
        float m = side == 0 ? -1f : 1f;   // right hand: thumb at -x
        Vector3 wrist = new Vector3(0f, 1.1f, 0.35f);
        p[0] = new Pose(wrist, Quaternion.identity);
        p[1] = new Pose(wrist + new Vector3(0f, 0f, 0.045f), Quaternion.identity);
        float[] seg = { 0.045f, 0.028f, 0.022f, 0.02f };
        for (int f = 0; f < 4; f++)
        {
            int b = 6 + 5 * f;
            float x = m * (-0.022f + 0.016f * f);
            p[b] = new Pose(wrist + new Vector3(x * 0.4f, 0f, 0.01f), Quaternion.identity);
            Vector3 at = wrist + new Vector3(x, 0f, 0.085f - 0.004f * Mathf.Abs(f - 1));
            p[b + 1] = new Pose(at, Quaternion.identity);
            float a = 0f;
            for (int k = 0; k < 3; k++)
            {
                a += grip * 1.2f;
                at += new Vector3(0f, -Mathf.Sin(a), Mathf.Cos(a)) * seg[k + 1] * (f == 3 ? 0.8f : 1f);
                p[b + 2 + k] = new Pose(at, Quaternion.identity);
            }
        }
        Vector3 t = wrist + new Vector3(m * -0.02f, -0.01f, 0.02f);
        Vector3 dir = new Vector3(m * -0.6f + m * 0.7f * grip, -0.3f - 0.2f * grip, 0.75f).normalized;
        for (int k = 0; k < 4; k++) { p[2 + k] = new Pose(t, Quaternion.identity); t += dir * (k == 0 ? 0.035f : 0.03f); }
        return p;
    }

    static TFMessageMsg Tf(string parent, string child)
        => new TFMessageMsg(new[]
        {
            new TransformStampedMsg(new HeaderMsg(new TimeMsg(), parent), child,
                                    new TransformMsg(new Vector3Msg(0, 0, 0), new QuaternionMsg(0, 0, 0, 1))),
        });
    static void FeedTf(RobotModel model, TFMessageMsg msg)
        => typeof(RobotModel).GetMethod("OnTf", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(model, new object[] { msg });

    static void FeedStatus(string json)
        => typeof(HandRetargetStatus).GetMethod("OnMessage", BindingFlags.Instance | BindingFlags.NonPublic)
               .Invoke(Object.FindFirstObjectByType<HandRetargetStatus>(), new object[] { new StringMsg(json) });

    static Transform Find(Transform root, string name)
        => root.GetComponentsInChildren<Transform>(true).FirstOrDefault(t => t.name == name);

    static void Shot(string name, Vector3 pos, Vector3 target, float fov)
    {
        var go = new GameObject("VerifyCam");
        var cam = go.AddComponent<Camera>();
        go.transform.SetPositionAndRotation(pos, Quaternion.LookRotation(target - pos, Vector3.up));
        var main = Camera.main;
        cam.fieldOfView = fov; cam.aspect = 16f / 9f; cam.nearClipPlane = 0.02f; cam.farClipPlane = 200f;
        cam.stereoTargetEye = StereoTargetEyeMask.None;
        if (main != null) { cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; cam.cullingMask = main.cullingMask; }
        var rt = new RenderTexture(1600, 900, 24);
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
        tex.Apply();
        RenderTexture.active = null;
        string path = Path.Combine(ShotDir, name + ".png");
        File.WriteAllBytes(path, tex.EncodeToPNG());
        cam.targetTexture = null; Object.DestroyImmediate(rt); Object.DestroyImmediate(go); Object.DestroyImmediate(tex);
        Debug.Log($"[Verify]     screenshot {path} (fov {fov:F0})");
    }

    // Side view of one hand (forearm across the picture), HUD canvases hidden for the shot.
    static void HandShot(string name, RobotModel model, string side, float dist = 0.38f)
    {
        var elbow = model.Frame($"arm_{side}_elbow_link"); var eff = model.Frame($"hand_{side}_end_effector_link");
        Vector3 fwd = (eff.position - elbow.position).normalized, perp = Vector3.Cross(fwd, Vector3.up);
        if (perp.sqrMagnitude < 1e-4f) perp = Vector3.right;
        perp.Normalize();
        if (Vector3.Dot(perp, eff.position - model.transform.position) < 0f) perp = -perp;
        var hidden = Object.FindObjectsByType<Canvas>(FindObjectsSortMode.None).Where(c => c.enabled).ToArray();
        foreach (var c in hidden) c.enabled = false;
        Shot(name, eff.position + perp * dist + Vector3.up * 0.12f - fwd * 0.08f, eff.position + fwd * 0.03f, 35f);
        foreach (var c in hidden) c.enabled = true;
    }

    static IEnumerator Main()
    {
        PlayerPrefs.DeleteAll();
        PlayerPrefs.SetString("RosIPAddress", "127.0.0.2");   // isolated: never reach a live ros_tcp_endpoint
        PlayerPrefs.Save();
        HudTheme.Reload();
        StaticChecks();

        var profile = AssetDatabase.LoadAssetAtPath<RobotProfile>("Assets/Robots/SOBIT_HOME.asset");
        Check(profile != null && profile.handVariants.Length == 4, $"SOBIT_HOME handVariants: {profile?.handVariants.Length}");
        Check(profile.modelPrefab != null && Find(profile.modelPrefab.transform, "right_hand_root") != null
              && Find(profile.modelPrefab.transform, "hand_right_end_effector_link__yubi") != null,
              "SOBIT_HOME.prefab has the YUBI links and the __yubi copies (rebuilt with tools/models/sobit_home/sobit_home.urdf)");

        EditorSceneManager.OpenScene("Assets/Scenes/TeleopScene.unity");
        RobotProfile.Selected = profile;
        Object.FindFirstObjectByType<QuestControllerPublisher>().controlRobot = false;
        EditorApplication.EnterPlaymode();
        while (!Application.isPlaying) yield return Wait(0.1);
        Object.FindFirstObjectByType<QuestControllerPublisher>().controlRobot = false;
        yield return Wait(3.0);
        var hud = Object.FindFirstObjectByType<TeleopHud>();
        hud.SetRobotModel(true, save: false);
        hud.SetCameraLayout(FirstPersonView.LayoutFirstPerson, save: false);
        yield return Wait(1.0);

        // (a) hand variants: EN02-OP shown on both sides until YUBI joints arrive on the right
        var model = Object.FindFirstObjectByType<RobotModel>();
        Check(model != null, "robot model in first person");
        if (model == null) { EditorApplication.ExitPlaymode(); yield break; }
        var effR = model.Frame("hand_right_end_effector_link");
        var copyR = model.Frame("hand_right_end_effector_link__yubi");
        Check(model.HandVariant(RobotProfile.Side.Left) == "en02_op" && model.HandVariant(RobotProfile.Side.Right) == "en02_op"
              && model.Frame("hand_right_connector_link") != null && !model.Frame("hand_right_connector_link").gameObject.activeInHierarchy
              && model.Frame("hand_right_cmc_link").gameObject.activeInHierarchy,
              "default: EN02-OP shown on both sides, YUBI subtrees hidden");
        HandShot("hand_model_en02_right", model, "right");

        FeedTf(model, Tf("right_hand_root", "right_right_finger_link"));
        yield return Wait(0.3);
        Check(model.HandVariant(RobotProfile.Side.Right) == "yubi" && model.HandVariant(RobotProfile.Side.Left) == "en02_op",
              $"YUBI finger on /tf: right -> {model.HandVariant(RobotProfile.Side.Right)}, left stays {model.HandVariant(RobotProfile.Side.Left)}");
        Check(model.Frame("hand_right_connector_link").gameObject.activeInHierarchy && !model.Frame("hand_right_cmc_link").gameObject.activeInHierarchy,
              "right: YUBI shown, EN02-OP hidden");
        Check(effR != null && copyR != null && effR.parent == copyR && Vector3.Distance(effR.position, copyR.position) < 1e-5f,
              "hand_right_end_effector_link pinned to its __yubi copy (ArmTargets / HandCamPip follow the gripper)");
        HandShot("hand_model_yubi_right", model, "right");

        FeedTf(model, Tf("hand_right_finger_l_mcp_link", "hand_right_finger_l_pip_link"));
        yield return Wait(0.3);
        Check(model.HandVariant(RobotProfile.Side.Right) == "en02_op" && effR.parent != copyR && model.Frame("hand_right_cmc_link").gameObject.activeInHierarchy,
              "EN02-OP finger on /tf: back to EN02-OP, end effector released");
        FeedTf(model, Tf("right_hand_root", "right_right_finger_link"));
        yield return Wait(0.3);

        // (b) strip HAND group: left EN02-OP holding (dex), right YUBI tracking
        var strip = hud.Strip;
        FeedStatus("{\"side\":\"left\",\"hand\":\"en02_op\",\"backend\":\"dex\",\"mode\":\"3finger\",\"state\":\"lost\"}");
        FeedStatus("{\"side\":\"right\",\"hand\":\"yubi\",\"backend\":\"rules\",\"mode\":\"\",\"state\":\"tracked\"}");
        yield return Wait(0.6);
        var group = strip != null ? Find(strip.transform, "Hand Group") : null;
        Check(strip != null && strip.HandShown && group != null && group.gameObject.activeSelf, "strip HAND group shown while hand_retarget publishes");
        if (group != null)
        {
            var labels = group.GetComponentsInChildren<TextMeshProUGUI>(true).Where(t => t.name == "Hand Label").Select(t => t.text).ToArray();
            var details = group.GetComponentsInChildren<TextMeshProUGUI>(true).Where(t => t.name == "Hand Detail").Select(t => t.text).ToArray();
            Check(labels.SequenceEqual(new[] { "L HOLD", "R tracking" }) && details.SequenceEqual(new[] { "3finger · dex", "yubi · rules" }),
                  $"HAND labels [{string.Join(", ", labels)}], details [{string.Join(", ", details)}]");
            var head = FirstPersonView.Head;
            Shot("hand_strip", head.position, group.position, 30f);
        }

        // (c) ghost: synthetic hands at the robot's end effectors
        HandGhost.DebugSource = (side, poses) => { Array.Copy(Synthetic(side, _grip), poses, poses.Length); return true; };
        FeedStatus("{\"side\":\"left\",\"hand\":\"en02_op\",\"backend\":\"dex\",\"mode\":\"3finger\",\"state\":\"tracked\"}");
        yield return Wait(0.5);
        var ghost = Object.FindFirstObjectByType<HandGhost>();
        Check(ghost != null && ghost.LeftShown && ghost.RightShown, $"ghost shown on both sides (L {ghost?.LeftShown}, R {ghost?.RightShown})");
        var tip = ghost != null ? Find(ghost.transform, "Ghost Right Tip 1") : null;
        var effector = model.Frame("hand_right_end_effector_link");
        Check(tip != null && effector != null && Vector3.Distance(tip.position, effector.position) < 0.2f,
              $"right ghost next to the YUBI end effector ({(tip != null && effector != null ? Vector3.Distance(tip.position, effector.position) : -1f):F3} m)");
        HandShot("hand_ghost_right_yubi", model, "right");
        _grip = 0.8f;
        yield return Wait(0.3);
        HandShot("hand_ghost_left_en02", model, "left");
        Shot("hand_fp_view", FirstPersonView.Head.position, FirstPersonView.Head.position + FirstPersonView.Head.forward, 90f);
        foreach (var card in Object.FindObjectsByType<CameraCard>(FindObjectsSortMode.None))
        {
            var n = card.NameLabel;
            float h = n.fontSize * n.transform.lossyScale.y;   // world metres
            float d = Vector3.Distance(FirstPersonView.Head.position, n.transform.position);
            Debug.Log($"[Verify] name '{card.name}': {h * 1000f:F1} mm at {d:F2} m = {Mathf.Rad2Deg * h / Mathf.Max(d, 0.01f):F2} deg");
            if (card.name.StartsWith("Hand Cam") && card.gameObject.activeInHierarchy)
                Shot("hand_cam_card_" + card.name.Substring(9).Replace(' ', '_'), FirstPersonView.Head.position, card.transform.position, 70f);
        }

        // (d) status stops: ghost and group go
        HandGhost.DebugSource = (side, poses) => false;
        yield return Wait(0.3);
        Check(!ghost.LeftShown && !ghost.RightShown, "ghost hidden while the hand is not tracked");
        yield return Wait(3.5);
        Check(!strip.HandShown, "HAND group hidden once hand_retarget is silent (3 s)");

        HandGhost.DebugSource = null;
        EditorApplication.ExitPlaymode();
        while (Application.isPlaying) yield return Wait(0.1);
        PlayerPrefs.DeleteAll();
        PlayerPrefs.Save();
    }
}
