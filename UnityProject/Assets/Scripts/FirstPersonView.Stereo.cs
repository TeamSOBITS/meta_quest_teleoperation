using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.UI;

/// <summary>
/// Stereo head camera (<see cref="RobotProfile.CameraConfig.stereoRightSuffix"/>): the head card's image is the left
/// eye's, a second image beside it (same size, one baseline to the right in the card's plane) the right eye's, each
/// drawn to its own eye by the Hud/UndistortImage shader (_Eye). Each image sits in front of its own camera (the left
/// one baseline/2 left of the camera frame, the right one baseline/2 right), so the disparity in the images is
/// what the eyes get: depth from the two camera streams alone. The right stream has its own subscriber and decoder
/// (it is not a camera panel). No right frame for <see cref="StereoTimeoutS"/>: mono (left image to both eyes).
/// </summary>
public partial class FirstPersonView
{
    const float StereoTimeoutS = 1f;
    static readonly int EyeId = Shader.PropertyToID("_Eye");
    public static readonly int EyeOverrideId = Shader.PropertyToID("_HudEyeOverride");

    RawImage _rightView;
    Texture2D _rightTex;
    byte[] _rightBuf;
    CompressedImageMsg _rightCompressed;
    ImageMsg _rightRaw;
    double _rightLast = -1.0;
    bool _rightSubscribed, _stereo;
    Material _leftEyeMat, _rightEyeMat;

    public bool StereoActive => _stereo;
    public int RightFrames { get; private set; }
    public RawImage RightView => _rightView;
    float Baseline => _profile?.FirstPersonCamera != null ? _profile.FirstPersonCamera.stereoBaselineM : 0f;
    float LeftEyeShift => _stereo ? -Baseline / 2f : 0f;

    void BuildRightEye()
    {
        var cam = _profile.FirstPersonCamera;
        if (cam == null || string.IsNullOrEmpty(cam.stereoRightSuffix) || _view == null) return;
        SubscribeRight(cam);
        var go = new GameObject("FPV Image Right", typeof(RectTransform), typeof(RawImage));
        var rt = (RectTransform)go.transform;
        rt.SetParent(_viewRt, false);   // first child: over the left image, under the view's badge and labels
        rt.SetAsFirstSibling();
        rt.anchorMin = Vector2.zero; rt.anchorMax = Vector2.one; rt.pivot = new Vector2(0.5f, 0.5f);
        rt.sizeDelta = Vector2.zero;
        _rightView = go.GetComponent<RawImage>();
        _rightView.raycastTarget = false;
        go.SetActive(false);
        _stereo = false;
        RefreshEyeMaterials();
    }

    void DestroyRightEye()
    {
        _rightView = null;   // a child of the card, gone with it
        _stereo = false;
    }

    void SubscribeRight(RobotProfile.CameraConfig cam)
    {
        if (_rightSubscribed) return;
        _rightSubscribed = true;
        string topic = _profile.FullTopic(cam.stereoRightSuffix);
        var ros = ROSConnection.GetOrCreateInstance();
        if (topic.EndsWith(RosNames.CompressedSuffix) && !ImageSubscriber.Compressed)
            topic = topic.Substring(0, topic.Length - RosNames.CompressedSuffix.Length);   // as CameraStreams does
        if (topic.EndsWith(RosNames.CompressedSuffix))
            ros.Subscribe<CompressedImageMsg>(topic, m => { if (this != null) _rightCompressed = m; });
        else
            ros.Subscribe<ImageMsg>(topic, m => { if (this != null) _rightRaw = m; });
        DevLog.Log("FPV", $"stereo: right eye from {topic}");
    }

    // The eye materials: copies of the undistortion material (identity when the camera has no distortion).
    void RefreshEyeMaterials()
    {
        var template = _undistort != null ? _undistort : HudTheme.Assets != null ? HudTheme.Assets.undistort : null;
        if (_rightView == null || template == null) return;
        _leftEyeMat = new Material(template);
        _rightEyeMat = new Material(template);
        if (_undistort == null)
            foreach (var m in new[] { _leftEyeMat, _rightEyeMat })
            {
                m.SetVector(Undistort.KId, new Vector4(500f, 500f, 320f, 240f));   // K and size agree: identity
                m.SetVector(Undistort.DistId, Vector4.zero);
                m.SetVector(Undistort.Dist2Id, new Vector4(0f, 640f, 480f, 0f));
            }
        _leftEyeMat.SetFloat(EyeId, 1f);
        _rightEyeMat.SetFloat(EyeId, 2f);
        _rightView.material = _rightEyeMat;
        if (_stereo) _view.material = _leftEyeMat;
    }

    void StereoLateUpdate()
    {
        if (_rightView == null) return;
        if (_rightCompressed != null || _rightRaw != null)
        {
            bool ok;
            if (_rightCompressed != null)
            {
                if (_rightTex == null) _rightTex = new Texture2D(2, 2, TextureFormat.RGB24, false);
                ok = _rightTex.LoadImage(_rightCompressed.data);
            }
            else ok = RawImageDecoder.TryDecode(_rightRaw, ref _rightTex, ref _rightBuf);
            _rightCompressed = null;
            _rightRaw = null;
            if (ok) { _rightLast = Time.unscaledTimeAsDouble; RightFrames++; }
        }
        bool want = _rightTex != null && CameraOn && Time.unscaledTimeAsDouble - _rightLast < StereoTimeoutS && _rightEyeMat != null;
        if (want != _stereo)
        {
            _stereo = want;
            _rightView.gameObject.SetActive(want);
            _view.material = want ? _leftEyeMat : _undistort;
            if (!Stamped) _canvasRt.localPosition = new Vector3(LeftEyeShift, 0f, QuadDistance);
            DevLog.Log("FPV", want ? $"stereo on (baseline {Baseline * 1000f:F0} mm)" : "stereo off: no right eye frames, mono");
        }
        if (!_stereo) return;
        // the left image's rect, one baseline to the right in the card's plane
        Vector3 shift = _viewRt.InverseTransformVector(_canvasRt.right * Baseline);
        _rightView.rectTransform.anchoredPosition = new Vector2(shift.x, shift.y);
        _rightView.uvRect = _view.uvRect;
        _rightView.texture = _rightTex;
    }
}
