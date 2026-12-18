using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.XR.Interaction.Toolkit.Inputs;

/// <summary>
/// The bar's Input switch and Record / Save / Discard, for every robot: publishes the teleoperation input
/// ("controller" | "hand", on change and every <see cref="RepeatS"/> so a restarted hand_retarget picks it up) and
/// the recorder commands (sobits_teleop quest_record_bridge), both std_msgs/String under the robot namespace
/// (TeleopConventions.TeleopInputTopic / RecordCommandTopic). The input is published only once chosen here (kept
/// per robot); until then the switch shows the hand_retarget nodes' own input (<see cref="NodeInput"/>).
/// The input follows what the headset tracks: picking up the controllers selects controller, putting them down
/// (hand tracking) selects hand; the switch still overrides until the next change.
/// Lives next to QuestControllerPublisher and follows its namespace and Control robot switch.
/// </summary>
public class CollectControls : MonoBehaviour
{
    const float RepeatS = 1f;
    const string PrefKey = "CollectInput_";

    QuestControllerPublisher _controller;
    ROSConnection _ros;
    string _ns, _inputTopic, _recordTopic;
    bool _registered;
    float _nextInput;
    readonly StringMsg _msg = new StringMsg();

    string _chosen;   // the input chosen here (saved per robot); null = not chosen, the nodes keep theirs
    // The hand_retarget nodes' input (their status), set by the bar; shown until an input is chosen.
    public string NodeInput { get; set; }
    public string Input
    {
        get
        {
            Follow();   // the saved choice of this namespace
            return _chosen ?? (NodeInput == TeleopConventions.InputHand ? TeleopConventions.InputHand : TeleopConventions.InputController);
        }
    }
    public bool Chosen { get { Follow(); return _chosen != null; } }
    public bool HandInput => Input == TeleopConventions.InputHand;
    // Last command sent (tests read it); null before the first.
    public string LastCommand { get; private set; }

    public static CollectControls For(QuestControllerPublisher publisher)
    {
        var c = publisher.GetComponent<CollectControls>();
        return c != null ? c : publisher.gameObject.AddComponent<CollectControls>();
    }

    void Awake()
    {
        _controller = GetComponent<QuestControllerPublisher>();
        _ros = _controller.ros;
    }

    void OnEnable()
    {
        XRInputModalityManager.currentInputMode.Subscribe(OnInputModeChanged);
        OnInputModeChanged(XRInputModalityManager.currentInputMode.Value);
    }

    void OnDisable() => XRInputModalityManager.currentInputMode.Unsubscribe(OnInputModeChanged);

    void OnInputModeChanged(XRInputModalityManager.InputMode mode)
    {
        if (mode == XRInputModalityManager.InputMode.TrackedHand) SetInput(TeleopConventions.InputHand);
        else if (mode == XRInputModalityManager.InputMode.MotionController) SetInput(TeleopConventions.InputController);
    }

    public void SetInput(string input)
    {
        Follow();
        _chosen = input == TeleopConventions.InputHand ? TeleopConventions.InputHand : TeleopConventions.InputController;
        PlayerPrefs.SetString(PrefKey + _ns, _chosen);
        _nextInput = 0f;   // publish at once
    }

    public void ToggleInput() => SetInput(HandInput ? TeleopConventions.InputController : TeleopConventions.InputHand);

    // The record button: record when stopped, pause while recording, resume while paused (as the gamepad button).
    public static string RecordCommand(VlaStatusRule.Look look)
        => look == VlaStatusRule.Look.Recording ? "pause" : look == VlaStatusRule.Look.Paused ? "resume" : "record";

    public static string RecordLabel(VlaStatusRule.Look look)
        => look == VlaStatusRule.Look.Recording ? "Pause" : look == VlaStatusRule.Look.Paused ? "Resume" : "● Record";

    public void Record() => Send(RecordCommand(VlaStatus.Latest != null ? VlaStatus.Latest.Look : VlaStatusRule.Look.Hidden));
    public void Save() => Send("save");
    public void Discard() => Send("delete");

    void Send(string command)
    {
        LastCommand = command;
        if (!Ready()) { Debug.LogWarning($"[Collect] not connected, '{command}' dropped"); return; }
        _msg.data = command;
        _ros.Publish(_recordTopic, _msg);
        DevLog.Log("Collect", $"{_recordTopic} <- {command}");
    }

    bool Ready()
    {
        if (!_controller.controlRobot || !_controller.RegistrationReady) return false;
        Follow();
        if (!_registered)
        {
            _ros.RegisterPublisher<StringMsg>(_inputTopic);
            _ros.RegisterPublisher<StringMsg>(_recordTopic);
            _registered = true;
            _nextInput = 0f;
        }
        return true;
    }

    // Topics follow the namespace (an added robot's Joy namespace can change); the input is kept per namespace.
    void Follow()
    {
        if (_inputTopic != null && _controller.robotNamespace == _ns) return;
        _ns = _controller.robotNamespace;
        string prefix = string.IsNullOrEmpty(_ns) ? "/" : "/" + _ns + "/";
        _inputTopic = prefix + TeleopConventions.TeleopInputTopic;
        _recordTopic = prefix + TeleopConventions.RecordCommandTopic;
        _chosen = PlayerPrefs.HasKey(PrefKey + _ns) ? PlayerPrefs.GetString(PrefKey + _ns) : null;
        var mode = XRInputModalityManager.currentInputMode.Value;   // what is tracked now beats the saved choice
        if (mode == XRInputModalityManager.InputMode.TrackedHand) _chosen = TeleopConventions.InputHand;
        else if (mode == XRInputModalityManager.InputMode.MotionController) _chosen = TeleopConventions.InputController;
        _registered = false;
    }

    void Update()
    {
        if (Time.unscaledTime < _nextInput || !Ready() || _chosen == null) return;
        _nextInput = Time.unscaledTime + RepeatS;
        _msg.data = Input;
        _ros.Publish(_inputTopic, _msg);
    }
}
