// Live demo of hand retargeting as seen in the Quest (VERIFY_LIVE=1, sobits_teleop robot_name:=yubi_floating + fake_quest_app --hands both):
// the app's hand meshes are posed from the same /<ns>/quest/hand/*/joints the retargeting reads (no hand tracking in
// the editor; the app's input is Hand), the End effector only (YUBI) model follows the sim's /tf, the head camera image the sim.
// Frames: first-person view from the fake headset and a close-up of the right hand, under <shots>/retarget/frames.
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using RosMessageTypes.Geometry;
using RosMessageTypes.Tf2;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.XR.Hands;
using UnityEngine.XR.Interaction.Toolkit.Inputs;
using Object = UnityEngine.Object;

public static class RetargetClip
{
    static IEnumerator _run; static double _until; static int _fail, _pass;
    const string Asset = "Assets/Robots/YUBI_FLOATING.asset", Ns = "yubi_floating";
    const int Frames = 240;          // 24 s at 10 fps: four grip cycles of the fake app
    const float FrameS = 0.1f;

    static string ShotDir
    {
        get
        {
            string d = Path.Combine(Environment.GetEnvironmentVariable("VERIFY_SHOTS") ?? "Temp/verify_shots", "retarget");
            Directory.CreateDirectory(Path.Combine(d, "frames"));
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
                Debug.Log(_fail == 0 ? $"[Verify] ALL RETARGET CHECKS PASSED ({_pass})" : $"[Verify] {_fail} RETARGET CHECK(S) FAILED");
                EditorApplication.Exit(_fail == 0 ? 0 : 1);
            }
        }
        catch (Exception e) { Debug.LogException(e); EditorApplication.Exit(3); }
    }
    static object Wait(double s) { _until = EditorApplication.timeSinceStartup + s; return null; }
    static void Check(bool ok, string what) { if (ok) _pass++; else _fail++; Debug.Log("[Verify] " + (ok ? "PASS " : "FAIL ") + what); }

    // Poses one hand mesh from the 26 joint positions each frame: bones aim at the next joint of their chain,
    // up = the wrist's up (the back of the hand); the synthetic joints all carry the wrist rotation.
    class HandPoser : MonoBehaviour
    {
        public Transform space;
        public Transform[] bones;
        public Vector3[] pos;
        public Quaternion wrist = Quaternion.identity;
        public int received;
        static readonly int[][] Chains = { new[] { 2, 3, 4, 5 }, new[] { 6, 7, 8, 9, 10 }, new[] { 11, 12, 13, 14, 15 },
                                           new[] { 16, 17, 18, 19, 20 }, new[] { 21, 22, 23, 24, 25 } };

        void LateUpdate()
        {
            if (pos == null) return;
            Vector3 up = space.rotation * wrist * Vector3.up;
            Vector3 W(int i) => space.TransformPoint(pos[i]);
            var hand = Quaternion.LookRotation(W(12) - W(0), up);
            Set(0, W(0), hand);
            Set(1, W(1), hand);
            foreach (var c in Chains)
                for (int k = 0; k < c.Length; k++)
                {
                    Vector3 along = k + 1 < c.Length ? W(c[k + 1]) - W(c[k]) : W(c[k]) - W(c[k - 1]);
                    Set(c[k], W(c[k]), Quaternion.LookRotation(along, up));
                }
        }

        void Set(int i, Vector3 p, Quaternion q)
        {
            if (bones[i] != null) bones[i].SetPositionAndRotation(p, q);
        }
    }

    static IEnumerator Main()
    {
        PlayerPrefs.DeleteAll();
        PlayerPrefs.SetString("RosIPAddress", "127.0.0.1");
        PlayerPrefs.SetString("CollectInput_" + Ns, "hand");   // as after pressing Input: Hand (the app sends it at start)
        PlayerPrefs.Save();
        HudTheme.Reload();
        var profile = AssetDatabase.LoadAssetAtPath<RobotProfile>(Asset);
        EditorSceneManager.OpenScene("Assets/Scenes/TeleopScene.unity");
        RobotProfile.Selected = profile;
        Object.FindFirstObjectByType<ImageSubscriber>().defaultProfile = profile;
        EditorApplication.EnterPlaymode();
        while (!Application.isPlaying) yield return Wait(0.1);
        // the fake app is the headset: the editor publishes nothing
        Object.FindFirstObjectByType<QuestControllerPublisher>().controlRobot = false;
        yield return Wait(4.0);

        var hud = Object.FindFirstObjectByType<TeleopHud>();
        var fpv = Object.FindFirstObjectByType<FirstPersonView>();
        var model = Object.FindFirstObjectByType<RobotModel>();
        Check(hud.FirstPerson && model != null && Mathf.Approximately(hud.HandOpacity, 0.5f),
              $"first person with the YUBI model, hand models at {HandModelFade.Label(hud.HandOpacity)}");
        Transform space = fpv.transform.parent;
        var head = new GameObject("Verify Head").transform;
        head.SetParent(space, false);
        FirstPersonView.HeadOverride = head;
        var ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<TFMessageMsg>(RosNames.Tf, msg =>
        {
            if (head == null || msg?.transforms == null) return;
            foreach (var t in msg.transforms)
                if (t.child_frame_id == TeleopConventions.Hmd)
                {
                    head.localPosition = t.transform.translation.From<FLU>();   // the app sends FLU
                    head.localRotation = t.transform.rotation.From<FLU>();
                }
        });

        var modality = Object.FindFirstObjectByType<XRInputModalityManager>();
        var posers = new Dictionary<string, HandPoser>();
        foreach (var (side, root, prefix) in new[] { ("left", modality.leftHand, "L_"), ("right", modality.rightHand, "R_") })
        {
            root.SetActive(true);
            var meshCtl = root.GetComponentInChildren<XRHandMeshController>(true);
            var mesh = (SkinnedMeshRenderer)meshCtl.handMeshRenderer;
            meshCtl.enabled = false;
            mesh.enabled = true;
            mesh.updateWhenOffscreen = true;
            foreach (var d in root.GetComponentsInChildren<XRHandSkeletonDriver>(true)) d.enabled = false;
            var byName = new Dictionary<string, Transform>();
            foreach (var t in root.GetComponentsInChildren<Transform>(true)) byName[t.name] = t;
            var poser = root.AddComponent<HandPoser>();
            poser.space = space;
            poser.bones = new Transform[XRHandJointID.EndMarker.ToIndex()];
            int found = 0;
            for (int i = 0; i < poser.bones.Length; i++)
                if (byName.TryGetValue(prefix + XRHandJointIDUtility.FromIndex(i), out var b)) { poser.bones[i] = b; found++; }
            Check(found == poser.bones.Length, $"{side} hand mesh: {found}/{poser.bones.Length} bones");
            posers[side] = poser;
            ros.Subscribe<PoseArrayMsg>($"/{Ns}/quest/hand/{side}/joints", msg =>
            {
                if (poser == null || msg.poses.Length != poser.bones.Length) return;
                poser.pos ??= new Vector3[msg.poses.Length];
                for (int i = 0; i < msg.poses.Length; i++) poser.pos[i] = msg.poses[i].position.From<FLU>();
                poser.wrist = msg.poses[0].orientation.From<FLU>();
                poser.received++;
            });
        }
        yield return Wait(3.0);
        Check(posers["left"].received > 30 && posers["right"].received > 30,
              $"hand joints from the fake app: left {posers["left"].received}, right {posers["right"].received}");

        // close-up: right of the right hand, nearly level, looking at it (tracking space, Unity axes): with the palms
        // facing each other the jaws open up and down in profile
        var right = model.Frame("right_float_z_link");
        var gripperStart = right != null ? right.position : Vector3.zero;
        float moved = 0f;
        for (int i = 0; i < Frames; i++)
        {
            ShotFrom($"frames/fp{i:000}", head.position, head.rotation, 80f);
            Vector3 at = right != null ? right.position : space.TransformPoint(new Vector3(0.2f, 0.9f, 0.4f));
            Vector3 eye = at + space.TransformVector(new Vector3(0.3f, 0.06f, 0.02f));
            ShotFrom($"frames/cu{i:000}", eye, Quaternion.LookRotation(at - eye, Vector3.up), 45f);
            if (right != null) moved = Mathf.Max(moved, Vector3.Distance(right.position, gripperStart));
            yield return Wait(FrameS);
        }
        Check(moved > 0.05f, $"right gripper follows the hand in the sim ({moved * 100f:F1} cm travel)");
        FirstPersonView.HeadOverride = null;
        EditorApplication.ExitPlaymode();
        while (Application.isPlaying) yield return Wait(0.1);
    }

    static void ShotFrom(string name, Vector3 pos, Quaternion rot, float fov)
    {
        var go = new GameObject("VerifyCam");
        var cam = go.AddComponent<Camera>();
        go.transform.SetPositionAndRotation(pos, rot);
        cam.fieldOfView = fov; cam.aspect = 1.6f; cam.nearClipPlane = 0.02f; cam.farClipPlane = 200f;
        cam.stereoTargetEye = StereoTargetEyeMask.None;
        cam.clearFlags = Camera.main.clearFlags; cam.backgroundColor = Camera.main.backgroundColor;
        var rt = new RenderTexture(960, 600, 24);
        cam.targetTexture = rt;
        cam.Render();
        RenderTexture.active = rt;
        var tex = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
        tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0);
        tex.Apply();
        RenderTexture.active = null;
        File.WriteAllBytes(Path.Combine(ShotDir, name + ".png"), tex.EncodeToPNG());
        cam.targetTexture = null; Object.DestroyImmediate(rt); Object.DestroyImmediate(go); Object.DestroyImmediate(tex);
    }
}
