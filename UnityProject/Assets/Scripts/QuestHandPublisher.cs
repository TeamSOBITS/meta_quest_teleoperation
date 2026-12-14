using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;
using UnityEngine.XR.Hands;

// Hand tracking to ROS for sobits_teleop hand_retarget.py:
//  /<ns>/quest/hand/{left,right}/joints  geometry_msgs/PoseArray, 26 poses in XR Hands order (Wrist, Palm, then
//                                        each finger metacarpal..tip), FLU, frame = the robot base frame;
//                                        an empty array = that hand is not tracked.
//  /tf  <base> -> {left,right}_hand_odom  the wrist pose, for arm control from hand tracking.
// Reads the same tracking space as QuestControllerPublisher and follows its registration gate and controlRobot.
// Joint reading after UTXR XRHandJointDataSource (MIT, github.com/LiBinZyu/unified-teleop-xr).
[RequireComponent(typeof(QuestControllerPublisher))]
public class QuestHandPublisher : MonoBehaviour
{
    public bool publishHands = true;
    public float publishPeriod = 1.0f / 60.0f;

    const int JointCount = 26;
    static readonly DateTime UnixEpoch = new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);

    QuestControllerPublisher _controller;
    ROSConnection _ros;
    string _ns;
    float _elapsed;

    TimeMsg _stamp;
    HeaderMsg _header;
    readonly Side[] _sides = new Side[2];
    TransformStampedMsg[][] _tfBySubset;
    TFMessageMsg[] _tfMsgBySubset;

    class Side
    {
        public string Name, Topic, Frame;
        public PoseArrayMsg Full, Empty;
        public TransformStampedMsg Tf;
        public readonly Pose[] Poses = new Pose[JointCount];
    }

    void Start()
    {
        _controller = GetComponent<QuestControllerPublisher>();
        _ros = _controller.ros;
        _ns = _controller.robotNamespace;
        _stamp = new TimeMsg();
        _header = new HeaderMsg { frame_id = _controller.parent_frame_id, stamp = _stamp };
        _sides[0] = NewSide(TeleopConventions.LeftSide, TeleopConventions.LeftHand);
        _sides[1] = NewSide(TeleopConventions.RightSide, TeleopConventions.RightHand);
        _tfBySubset = new TransformStampedMsg[4][];
        _tfMsgBySubset = new TFMessageMsg[4];
        _tfBySubset[1] = new[] { _sides[0].Tf };
        _tfBySubset[2] = new[] { _sides[1].Tf };
        _tfBySubset[3] = new[] { _sides[0].Tf, _sides[1].Tf };
        for (int m = 1; m < 4; m++) _tfMsgBySubset[m] = new TFMessageMsg(_tfBySubset[m]);
    }

    Side NewSide(string name, string frame)
    {
        var topic = TopicFor(name);
        _ros.RegisterPublisher<PoseArrayMsg>(topic);
        var poses = new PoseMsg[JointCount];
        for (int i = 0; i < JointCount; i++)
            poses[i] = new PoseMsg { position = new PointMsg(), orientation = new QuaternionMsg() };
        return new Side
        {
            Name = name, Topic = topic, Frame = frame,
            Full = new PoseArrayMsg { header = _header, poses = poses },
            Empty = new PoseArrayMsg { header = _header, poses = new PoseMsg[0] },
            Tf = new TransformStampedMsg
            {
                header = _header, child_frame_id = frame,
                transform = new TransformMsg { translation = new Vector3Msg(), rotation = new QuaternionMsg() }
            }
        };
    }

    string TopicFor(string side)
    {
        var topic = string.Format(TeleopConventions.HandJointsTopic, side);
        return string.IsNullOrEmpty(_ns) ? "/" + topic : "/" + _ns + "/" + topic;
    }

    // Follows QuestControllerPublisher.SetNamespace: the old robot gets "not tracked", then topics move.
    void FollowNamespace()
    {
        if (_controller.robotNamespace == _ns) return;
        foreach (var side in _sides) _ros.Publish(side.Topic, side.Empty);
        _ns = _controller.robotNamespace;
        foreach (var side in _sides)
        {
            side.Topic = TopicFor(side.Name);
            _ros.RegisterPublisher<PoseArrayMsg>(side.Topic);
        }
    }

    void Update()
    {
        if (!publishHands || !_controller.controlRobot || !_controller.RegistrationReady) return;
        FollowNamespace();
        _elapsed += Time.deltaTime;
        if (_elapsed < publishPeriod) return;
        _elapsed = 0;

        var hands = HudInput.Hands;
        if (hands == null || !hands.running) return;
        long ns = (DateTime.UtcNow - UnixEpoch).Ticks * 100;
        _stamp.sec = (int)(ns / 1_000_000_000);
        _stamp.nanosec = (uint)(ns % 1_000_000_000);
        _header.frame_id = _controller.parent_frame_id;

        bool left = Publish(_sides[0], hands.leftHand);
        bool right = Publish(_sides[1], hands.rightHand);
        int mask = (left ? 1 : 0) | (right ? 2 : 0);
        if (mask != 0) _ros.Publish(RosNames.Tf, _tfMsgBySubset[mask]);
    }

    // Publishes the joints (or an empty array) and fills the wrist TF; true when the hand is tracked.
    bool Publish(Side side, XRHand hand)
    {
        bool ok = hand.isTracked;
        for (int i = 0; ok && i < JointCount; i++)
            ok = hand.GetJoint(XRHandJointIDUtility.FromIndex(i)).TryGetPose(out side.Poses[i]);
        if (!ok)
        {
            _ros.Publish(side.Topic, side.Empty);
            return false;
        }
        for (int i = 0; i < JointCount; i++) side.Poses[i] = TrackingCalibration.Apply(side.Poses[i]);   // floating: from the operator's spot
        for (int i = 0; i < JointCount; i++) Fill(side.Full.poses[i], side.Poses[i]);
        _ros.Publish(side.Topic, side.Full);

        var t = side.Tf.transform;
        Vector3<FLU> p = side.Poses[0].position.To<FLU>();
        Quaternion<FLU> q = side.Poses[0].rotation.To<FLU>();
        t.translation.x = p.x; t.translation.y = p.y; t.translation.z = p.z;
        t.rotation.x = q.x; t.rotation.y = q.y; t.rotation.z = q.z; t.rotation.w = q.w;
        return true;
    }

    static void Fill(PoseMsg m, Pose pose)
    {
        Vector3<FLU> p = pose.position.To<FLU>();
        Quaternion<FLU> q = pose.rotation.To<FLU>();
        m.position.x = p.x; m.position.y = p.y; m.position.z = p.z;
        m.orientation.x = q.x; m.orientation.y = q.y; m.orientation.z = q.z; m.orientation.w = q.w;
    }
}
