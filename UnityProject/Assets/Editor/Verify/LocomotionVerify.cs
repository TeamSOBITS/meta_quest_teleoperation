// Verify harness: joystick locomotion on a floating rig (YUBI_FLOATING) without a headset or sim. The controllers stay
// still in front of the head while the operator walks / strafes / turns (TrackingCalibration.Move, as the sticks do);
// a simulated sim drives the gripper roots towards Origin^-1 * controller with a lag and delivers them on /tf at 60 Hz
// with jittered stamps and arrival. Runs twice (locomotion carry on, then off: RobotModel.DebugNoCarry), checks the
// drawn gripper's jitter and films the head view: $VERIFY_SHOTS/locomotion/{on,off}/frame_*.jpg + times.txt.
// Run: tools/verify.sh --suite LocomotionVerify
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Object = UnityEngine.Object;

public static class LocomotionVerify
{
    static IEnumerator _run; static double _until; static int _fail, _pass;

    const float SimLagS = 0.25f;                         // drive time constant (~10 cm trail at 0.4 m/s, as measured)
    const double SimPeriodS = 1.0 / 60.0, SimStepJitterS = 0.003, ArriveMinS = 0.005, ArriveMaxS = 0.040;
    const int Width = 960, Height = 540;

    // Stick script: (seconds, left x, left y, right x)
    static readonly (float s, float lx, float ly, float rx)[] Script =
    {
        (0.6f, 0, 0, 0), (2.0f, 0, 1, 0), (0.5f, 0, 0, 0), (2.0f, 0, -1, 0), (0.5f, 0, 0, 0),
        (1.5f, 1, 0, 0), (1.5f, -1, 0, 0), (0.5f, 0, 0, 0), (2.0f, 0, 0, 1), (0.8f, 0, 0, 0),
    };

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
                Debug.Log(_fail == 0 ? $"[Verify] ALL LOCOMOTION CHECKS PASSED ({_pass})" : $"[Verify] {_fail} LOCOMOTION CHECK(S) FAILED");
                EditorApplication.Exit(_fail == 0 ? 0 : 1);
            }
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(3); }
    }
    static object Wait(double s) { _until = EditorApplication.timeSinceStartup + s; return null; }
    static void Check(bool ok, string what) { if (ok) _pass++; else _fail++; Debug.Log("[Verify] " + (ok ? "PASS " : "FAIL ") + what); }

    static string ShotDir(string sub)
    {
        string d = Path.Combine(Environment.GetEnvironmentVariable("VERIFY_SHOTS") ?? "Temp/verify_shots", "locomotion", sub);
        if (Directory.Exists(d)) Directory.Delete(d, true);
        Directory.CreateDirectory(d);
        return d;
    }

    static void FeedTf(RobotModel model, TFMessageMsg msg)
        => typeof(RobotModel).GetMethod("OnTf", BindingFlags.Instance | BindingFlags.NonPublic).Invoke(model, new object[] { msg });

    static TransformStampedMsg Stamped(string child, Pose rel, double stamp)
    {
        var t = new TimeMsg((int)Math.Floor(stamp), (uint)((stamp - Math.Floor(stamp)) * 1e9));
        return new TransformStampedMsg(new HeaderMsg(t, "base_footprint"), child,
                                       new TransformMsg(rel.position.To<FLU>(), rel.rotation.To<FLU>()));
    }

    static Pose Inv(Pose o, Pose x)
    {
        var inv = Quaternion.Inverse(o.rotation);
        return new Pose(inv * (x.position - o.position), inv * x.rotation);
    }

    static IEnumerator Main()
    {
        PlayerPrefs.DeleteAll();
        PlayerPrefs.SetString("RosIPAddress", "127.0.0.2");   // isolated: never reach a live ros_tcp_endpoint
        PlayerPrefs.Save();
        HudTheme.Reload();

        var profile = AssetDatabase.LoadAssetAtPath<RobotProfile>("Assets/Robots/YUBI_FLOATING.asset");
        Check(profile != null && profile.modelAtTrackingOrigin, "YUBI_FLOATING profile (floating rig)");
        EditorSceneManager.OpenScene("Assets/Scenes/TeleopScene.unity");
        RobotProfile.Selected = profile;
        Object.FindFirstObjectByType<ImageSubscriber>().defaultProfile = profile;   // the first play mode entry may drop Selected
        EditorApplication.EnterPlaymode();
        while (!Application.isPlaying) yield return Wait(0.1);
        var publisher = Object.FindFirstObjectByType<QuestControllerPublisher>();
        publisher.controlRobot = true;
        yield return Wait(3.0);
        var hud = Object.FindFirstObjectByType<TeleopHud>();
        hud.SetRobotModel(true, save: false);
        hud.SetCameraLayout(FirstPersonView.LayoutFirstPerson, save: false);
        yield return Wait(1.0);
        TrackingCalibration.Configure(true);   // the publisher sets it once ROS connects; this run is isolated
        var model = Object.FindFirstObjectByType<RobotModel>();
        var head = FirstPersonView.Head;
        var space = Camera.main != null ? Camera.main.transform.parent : null;
        Check(model != null && head != null && TrackingCalibration.Enabled, $"model {model != null}, head {head != null}, calibration on {TrackingCalibration.Enabled}");
        if (model == null || head == null) { EditorApplication.ExitPlaymode(); yield break; }

        // Controllers held still in tracking space, in front of the head, grippers pointing forward
        Pose headT = space != null ? new Pose(space.InverseTransformPoint(head.position), Quaternion.Inverse(space.rotation) * head.rotation)
                                   : new Pose(head.position, head.rotation);
        var yaw = Quaternion.Euler(0f, headT.rotation.eulerAngles.y, 0f);
        var ctl = new Dictionary<string, Pose>
        {
            ["right_mount_link"] = new Pose(headT.position + yaw * new Vector3(0.14f, -0.22f, 0.40f), yaw),
            ["left_mount_link"] = new Pose(headT.position + yaw * new Vector3(-0.14f, -0.22f, 0.40f), yaw),
        };

        var results = new StringBuilder();
        foreach (bool carry in new[] { true, false })
        {
            RobotModel.DebugNoCarry = !carry;
            string dir = ShotDir(carry ? "on" : "off");
            var times = new StringBuilder();
            var rng = new System.Random(7);
            TrackingCalibration.Request();   // recenter: both passes start from the same spot
            yield return Wait(0.5);

            // Sim state (rel poses), pending deliveries, origin history by local time for the sim's "send" side
            var sim = ctl.ToDictionary(k => k.Key, k => Inv(TrackingCalibration.Origin, k.Value));
            var pending = new List<(double at, TransformStampedMsg[] msg)>();
            double t0 = Time.unscaledTimeAsDouble, nextStep = t0, last = t0;
            var drawn = new List<(double t, Vector3 p)>();
            int frame = 0;
            float total = Script.Sum(s => s.s);
            int lastFrame = Time.frameCount;
            while (true)
            {
                while (Time.frameCount == lastFrame) yield return null;   // one step per player frame
                lastFrame = Time.frameCount;
                double now = Time.unscaledTimeAsDouble, el = now - t0;
                if (el > total) break;
                float acc = 0f; var seg = Script[^1];
                foreach (var s in Script) { if (el < acc + s.s) { seg = s; break; } acc += s.s; }
                var (stepV, yawDeg) = FloatingLocomotion.Step(new Vector2(seg.lx, seg.ly), 0f, new Vector2(seg.rx, 0f), 0f, (float)(now - last));
                TrackingCalibration.Move(stepV, yawDeg);
                last = now;

                // Sim: 60 Hz steps (jittered), first-order follow of the target sent with the current Origin
                while (nextStep <= now)
                {
                    float a = 1f - Mathf.Exp(-(float)SimPeriodS / SimLagS);
                    var msgs = new List<TransformStampedMsg>();
                    foreach (var k in ctl.Keys.ToList())
                    {
                        var target = Inv(TrackingCalibration.Origin, ctl[k]);
                        var cur = sim[k];
                        sim[k] = new Pose(Vector3.Lerp(cur.position, target.position, a), Quaternion.Slerp(cur.rotation, target.rotation, a));
                        msgs.Add(Stamped(k, sim[k], nextStep));
                    }
                    pending.Add((nextStep + ArriveMinS + rng.NextDouble() * (ArriveMaxS - ArriveMinS), msgs.ToArray()));
                    nextStep += SimPeriodS + (rng.NextDouble() * 2 - 1) * SimStepJitterS;
                }
                foreach (var p in pending.Where(p => p.at <= now).OrderBy(p => p.at).ToList())
                {
                    FeedTf(model, new TFMessageMsg(p.msg));
                    pending.Remove(p);
                }

                int placed = Time.frameCount;
                while (Time.frameCount == placed) yield return null;   // the next frame's LateUpdate placed the model
                lastFrame = Time.frameCount;
                var r = model.Frame("right_mount_link");
                if (r != null) drawn.Add((Time.unscaledTimeAsDouble, space != null ? space.InverseTransformPoint(r.position) : r.position));
                Film(Path.Combine(dir, $"frame_{frame:D5}.jpg"), head);
                times.AppendLine($"{frame} {Time.unscaledTimeAsDouble - t0:F4}");
                frame++;
            }
            File.WriteAllText(Path.Combine(dir, "times.txt"), times.ToString());
            float jitter = JitterMm(drawn);
            results.AppendLine($"{(carry ? "on" : "off")} frames={frame} jitter_rms_mm={jitter:F2}");
            Debug.Log($"[Verify]     carry {(carry ? "on" : "off")}: {frame} frames, drawn gripper jitter {jitter:F2} mm RMS");
            if (carry) Check(jitter > 0f && jitter < 1.5f, $"carry on: drawn gripper jitter {jitter:F2} mm RMS (< 1.5) while walking");
        }
        RobotModel.DebugNoCarry = false;
        File.WriteAllText(Path.Combine(Environment.GetEnvironmentVariable("VERIFY_SHOTS") ?? "Temp/verify_shots", "locomotion", "results.txt"), results.ToString());

        EditorApplication.ExitPlaymode();
        while (Application.isPlaying) yield return Wait(0.1);
        PlayerPrefs.DeleteAll();
        PlayerPrefs.Save();
    }

    // Deviation from a local quadratic fit (0.25 s window) in the floor plane: frame-to-frame jitter, not the motion
    static float JitterMm(List<(double t, Vector3 p)> d)
    {
        double sum = 0; int n = 0;
        for (int i = 0; i < d.Count; i++)
        {
            var w = d.Where(x => Math.Abs(x.t - d[i].t) < 0.125).ToList();
            if (w.Count < 6) continue;
            foreach (int axis in new[] { 0, 2 })
            {
                double fit = QuadAt(w.Select(x => x.t - d[i].t).ToArray(), w.Select(x => (double)x.p[axis]).ToArray());
                double e = d[i].p[axis] - fit; sum += e * e; n++;
            }
        }
        return n > 0 ? (float)(Math.Sqrt(sum / n) * 1000.0) : -1f;
    }

    // Least-squares y = a + b t + c t^2, returns a (the value at t = 0)
    static double QuadAt(double[] t, double[] y)
    {
        double[,] m = new double[3, 4];
        for (int i = 0; i < t.Length; i++)
        {
            double[] v = { 1, t[i], t[i] * t[i] };
            for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) m[r, c] += v[r] * v[c]; m[r, 3] += v[r] * y[i]; }
        }
        for (int c = 0; c < 3; c++)
        {
            int p = c; for (int r = c + 1; r < 3; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[p, c])) p = r;
            for (int k = 0; k < 4; k++) (m[c, k], m[p, k]) = (m[p, k], m[c, k]);
            for (int r = 0; r < 3; r++)
            {
                if (r == c || m[c, c] == 0) continue;
                double f = m[r, c] / m[c, c];
                for (int k = 0; k < 4; k++) m[r, k] -= f * m[c, k];
            }
        }
        return m[0, 3] / m[0, 0];
    }

    // The head's view tilted down to the grippers, from just behind the eyes so they and their cards are in the frame
    static void Film(string path, Transform head)
    {
        // No head camera frames here: its empty "Waiting" panel would hide the grippers
        var fpv = GameObject.Find("FPV Image");
        bool fpvOn = fpv != null && fpv.activeSelf;
        if (fpvOn) fpv.SetActive(false);
        var go = new GameObject("LocoCam");
        var cam = go.AddComponent<Camera>();
        go.transform.SetPositionAndRotation(head.position - head.forward * 0.05f, head.rotation * Quaternion.Euler(27f, 0f, 0f));
        var main = Camera.main;
        cam.fieldOfView = 70f; cam.aspect = (float)Width / Height; cam.nearClipPlane = 0.02f; cam.farClipPlane = 200f;
        cam.stereoTargetEye = StereoTargetEyeMask.None;
        if (main != null) { cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; cam.cullingMask = main.cullingMask; }
        var rt = RenderTexture.GetTemporary(Width, Height, 24);
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(Width, Height, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, Width, Height), 0, 0);
        RenderTexture.active = null;
        File.WriteAllBytes(path, tex.EncodeToJPG(85));
        cam.targetTexture = null; RenderTexture.ReleaseTemporary(rt); Object.DestroyImmediate(go); Object.DestroyImmediate(tex);
        if (fpvOn) fpv.SetActive(true);
    }
}
