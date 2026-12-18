using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// World-stable head camera image (every robot and end effector): each frame is put where the camera
/// was when it took the frame (the camera frame's pose at the image's header stamp, from the /tf history), not where
/// the camera is now. Turning the head then moves the view over a still image, as a window onto the scene, instead
/// of the image swimming with the camera's lag. Frames whose stamp is outside the history fall back to the newest pose.
///
/// The same history gives the view delay (<see cref="ViewDelayMs"/>) for robots whose camera follows the headset in
/// the tracking space (<see cref="RobotProfile.modelAtTrackingOrigin"/>): the lag that best matches the shown frames'
/// camera orientations to the headset's orientation history is the time from a head motion to the image that shows
/// it (network, sim, controller, render, encode, decode). Only measured while the head turns.
/// </summary>
public partial class FirstPersonView
{
    const int PoseHistory = 600;              // 6 s of headset samples (fit window + longest lag), of /tf at 100 Hz
    const double HeadSampleS = 0.01;
    const double MaxPoseGapS = 0.25;          // image stamp farther than this from the kept poses: newest pose
    const double DelayWindowS = 3.0, DelayFitEveryS = 1.0;
    const float DelayMinTurnDeg = 5f, DelayMaxFitDeg = 2f, DelaySmoothing = 0.3f;

    // o: TrackingCalibration.Origin when the pose arrived (floating rigs: the joystick moves it)
    struct StampedPose { public double t; public Vector3 p; public Quaternion q; public Pose o; }
    // The shown frame's quad (root-local) and the Origin it was placed under
    Vector3 _quadP; Quaternion _quadQ = Quaternion.identity; Pose _quadOrigin; bool _quadPlaced;
    readonly List<StampedPose> _camPoses = new List<StampedPose>();    // t = /tf stamp
    readonly List<StampedPose> _headPoses = new List<StampedPose>();   // t = Time.unscaledTime
    readonly List<StampedPose> _shownPoses = new List<StampedPose>();  // t = shown at, q = the frame's camera
    double _nextDelayFit;
    double _pendingStamp = -1.0;
    bool _framePending;

    bool Stamped => _profile != null && _camFrame != null;
    public int StampMatched { get; private set; }
    public int StampFallbacks { get; private set; }
    // Image stamp minus the newest camera pose stamp of the last frame (s): how old the frame was against /tf.
    public double LastStampLagS { get; private set; }
    // Time from a head motion to the image that shows it (ms, smoothed), -1 until measured.
    public static float ViewDelayMs { get; private set; } = -1f;
    public static int DelaySamples { get; private set; }
    // RMS headset-vs-frame angle at the fitted lag (deg): large = the camera does not follow the headset.
    public static float LastFitDeg { get; private set; } = -1f;

    // From LateUpdate (after RobotModel applied this frame's /tf).
    void StampedLateUpdate()
    {
        if (!Stamped || _model == null) return;
        var root = _model.Root;
        double stamp = _model.PoseStamp(_camFrame);
        if (stamp >= 0.0 && (_camPoses.Count == 0 || stamp > _camPoses[_camPoses.Count - 1].t))
            Push(_camPoses, new StampedPose { t = stamp, p = root.InverseTransformPoint(_camFrame.position),
                                              q = Quaternion.Inverse(root.rotation) * _camFrame.rotation,
                                              o = TrackingCalibration.Origin });
        var head = Head;
        if (head != null && (_headPoses.Count == 0 || Time.unscaledTimeAsDouble - _headPoses[_headPoses.Count - 1].t >= HeadSampleS))
            Push(_headPoses, new StampedPose { t = Time.unscaledTimeAsDouble, p = root.InverseTransformPoint(head.position),
                                               q = Quaternion.Inverse(root.rotation) * head.rotation });
        if (_framePending)
        {
            _framePending = false;
            PlaceQuadAt(_pendingStamp);
        }
        FollowLocomotion();
    }

    static void Push(List<StampedPose> list, StampedPose s)
    {
        if (list.Count >= PoseHistory) list.RemoveAt(0);
        list.Add(s);
    }

    // OnFrame: the quad moves in LateUpdate, once this frame's /tf is in the history.
    void StampedFrame(int index)
    {
        if (!Stamped) return;
        _pendingStamp = _images.FrameStamp(index);
        _framePending = true;
    }

    void PlaceQuadAt(double stamp)
    {
        if (_canvasRt == null || _camPoses.Count == 0) return;
        var newest = _camPoses[_camPoses.Count - 1];
        LastStampLagS = stamp - newest.t;
        StampedPose at;
        if (stamp < 0.0 || stamp > newest.t + MaxPoseGapS || stamp < _camPoses[0].t - MaxPoseGapS)
        {
            at = newest;
            StampFallbacks++;
        }
        else
        {
            at = Interpolate(_camPoses, stamp);
            StampMatched++;
        }
        _quadP = at.p + at.q * new Vector3(LeftEyeShift, 0f, QuadDistance);
        _quadQ = at.q;
        _quadOrigin = at.o;
        _quadPlaced = true;
        _canvasRt.localPosition = _quadP;
        _canvasRt.localRotation = _quadQ;
        if (_profile.modelAtTrackingOrigin) EstimateDelay(at.q);
    }

    // Floating rigs: joystick locomotion moves the model root (Origin) every display frame, frames come at the camera
    // rate: the shown frame's rotation is carried with the operator since its capture (no slide and snap back).
    // Position: on the current head, every display frame. The camera trails the head by a varying lag while the
    // operator moves, so frames placed at the camera's position jitter back and forth along the motion; rotation stays
    // world-stable (depth independent).
    void FollowLocomotion()
    {
        if (!_quadPlaced || !_profile.modelAtTrackingOrigin || !TrackingCalibration.Enabled) return;
        var now = TrackingCalibration.Origin;
        var inv = Quaternion.Inverse(now.rotation);
        var q = inv * _quadOrigin.rotation * _quadQ;
        var head = Head;
        _canvasRt.localRotation = q;
        _canvasRt.localPosition = head != null
            ? _model.Root.InverseTransformPoint(head.position) + q * new Vector3(LeftEyeShift, 0f, QuadDistance)
            : inv * (_quadOrigin.position + _quadOrigin.rotation * _quadP - now.position);
    }

    static StampedPose Interpolate(List<StampedPose> list, double t)
    {
        if (t <= list[0].t) return list[0];
        for (int i = 1; i < list.Count; i++)
        {
            if (list[i].t < t) continue;
            var a = list[i - 1]; var b = list[i];
            float u = b.t > a.t ? (float)((t - a.t) / (b.t - a.t)) : 1f;
            return new StampedPose { t = t, p = Vector3.Lerp(a.p, b.p, u), q = Quaternion.Slerp(a.q, b.q, u), o = b.o };
        }
        return list[list.Count - 1];
    }

    // Every second: the lag that best explains the last 3 s of shown frames as the headset's orientation that long
    // ago (least squares over 0-1000 ms, 5 ms steps). Needs the head to have turned (a still head fits any lag).
    void EstimateDelay(Quaternion camQ)
    {
        double now = Time.unscaledTimeAsDouble;
        Push(_shownPoses, new StampedPose { t = now, q = camQ });
        if (now < _nextDelayFit || _shownPoses.Count < 20 || _headPoses.Count < 20) return;
        _nextDelayFit = now + DelayFitEveryS;
        double from = now - DelayWindowS;
        float range = 0f;
        var first = _shownPoses[0].q;
        foreach (var s in _shownPoses) if (s.t >= from) range = Mathf.Max(range, Quaternion.Angle(first, s.q));
        if (range < DelayMinTurnDeg) return;
        int bestMs = -1; double bestErr = double.MaxValue;
        for (int ms = 0; ms <= 1000; ms += 5)
        {
            double err = 0; int n = 0, j = 0;   // both lists are in time order: one pass with a moving index
            foreach (var s in _shownPoses)
            {
                double t = s.t - ms / 1000.0;
                if (s.t < from || t < _headPoses[0].t) continue;
                while (j < _headPoses.Count - 2 && _headPoses[j + 1].t < t) j++;
                var a = _headPoses[j]; var b = _headPoses[j + 1];
                float u = b.t > a.t ? Mathf.Clamp01((float)((t - a.t) / (b.t - a.t))) : 1f;
                float d = Quaternion.Angle(Quaternion.Slerp(a.q, b.q, u), s.q);
                err += d * d; n++;
            }
            if (n >= 10 && err / n < bestErr) { bestErr = err / n; bestMs = ms; }
        }
        if (bestMs < 0) return;
        LastFitDeg = (float)System.Math.Sqrt(bestErr);
        if (LastFitDeg > DelayMaxFitDeg) return;   // the frames do not follow the headset (another head source?)
        ViewDelayMs = ViewDelayMs < 0f ? bestMs : Mathf.Lerp(ViewDelayMs, bestMs, DelaySmoothing);
        DelaySamples++;
    }

    static void ResetDelay() { ViewDelayMs = -1f; DelaySamples = 0; }
}
