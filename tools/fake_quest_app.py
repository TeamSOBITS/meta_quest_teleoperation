#!/usr/bin/env python3
"""Stand-in for the Quest app on the ROS-TCP link: what QuestControllerPublisher + QuestHandPublisher send.

Connects to ros_tcp_endpoint (default 127.0.0.1:10000), registers the same topics and sends, at --rate Hz:
  /tf                                  base_footprint -> hmd_odom, {left,right}_controller_odom, {left,right}_hand_odom
  /<ns>/joy                            sensor_msgs/Joy, 8 axes / 7 buttons, all zero (hands, no controllers)
  /<ns>/quest/hand/{left,right}/joints geometry_msgs/PoseArray, 26 XR Hands joints (empty = not tracked)
Hand shapes come from sobits_teleop's synthetic_hand (grip cycles 0..1). Poses are built in Unity space (RUF)
and converted with the ROS-TCP-Connector FLU formulas, as the app does. Run inside the ROS container:
  python3 tools/fake_quest_app.py --ns sobit_home --hands right --seconds 20 [--untracked 8:11] [--switch-ns 14:sobit_light]
  [--arm-enable --reach 0.1]   arm tracking (sobits_teleop arm_from_hand:=true), enable axis held
  [--controllers] [--look] [--input 5:hand] [--press 3:4,20:4,22:5]   floating collection (<hand>_floating):
  controllers move like the wrists and their triggers follow the grip cycle, the head looks left/right,
  /<ns>/quest/teleop_input is switched at T, Joy button IDX is held for 0.3 s at T (recorder: 4 record, 5 save).
  [--palms in|down]   tracked hands with the palms facing each other (default, thumbs up) or down.
  [--walk]   walking (<hand>_floating, gz world table_top.sdf): stand 1 m behind the table, walk 0.75 m to it, then circle it
  once (radius 1 m, 30 s) facing it, hands in front of the body; the head yaws through a full turn.
"""
import argparse
import math
import os
import socket
import struct
import sys
import threading
import time

import numpy as np
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.join(get_package_prefix('sobits_teleop'), 'lib', 'sobits_teleop'))
from hand_retarget_core import synthetic_hand  # noqa: E402


# ROS-TCP-Connector ROSGeometry FLU (CoordinateSpaces.cs): Unity RUF <-> ROS FLU
def flu_from_ruf(v):
    return np.array([v[2], -v[0], v[1]])


def ruf_from_flu(v):
    return np.array([-v[1], v[2], v[0]])


def flu_quat_from_ruf(q):  # (x, y, z, w)
    return (q[2], -q[0], q[1], -q[3])


def ruf_quat_from_flu(q):
    return (-q[1], q[2], q[0], -q[3])


# Table centre (0.75, 0) in base_footprint; the walk: stand at x = -1 (0-3 s), walk to x = -0.25 (3-6 s), circle the
# table at 1 m facing it (6-36 s, counter-clockwise: the yaw passes +-pi on the far side), stand (36 s on).
def walk_pose(t):
    cx = 0.75
    if t < 6.0:
        x = -1.0 + 0.75 * min(1.0, max(0.0, (t - 3.0) / 3.0))
        return x, 0.0, 0.0
    a = math.pi + 2 * math.pi * min(1.0, (t - 6.0) / 30.0)   # angle of the body around the centre
    return cx + math.cos(a), math.sin(a), math.atan2(-math.sin(a), cx - (cx + math.cos(a)))


def quat_from_yaw_pitch(yaw, pitch):
    """FLU (x, y, z, w) for yaw about z then pitch about y."""
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def quat_mul(a, b):  # (x, y, z, w): a then b in a's frame
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def palm_roll(side, palms):  # hand frame: x along the fingers, z out of the back of the hand
    a = 0.0 if palms == 'down' else (math.pi / 4 if side == 'right' else -math.pi / 4)   # half angle of +-90 deg
    return (math.sin(a), 0.0, 0.0, math.cos(a))


def quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Link:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.lock = threading.Lock()
        threading.Thread(target=self._drain, daemon=True).start()   # endpoint -> app traffic is not needed

    def _drain(self):
        try:
            while self.sock.recv(65536):
                pass
        except OSError:
            pass

    def _send(self, dest, payload):
        d = dest.encode()
        with self.lock:
            self.sock.sendall(struct.pack('<I', len(d)) + d + struct.pack('<I', len(payload)) + payload)

    def register(self, topic, msg_type):
        cmd = ('{"topic":"%s","message_name":"%s","queue_size":10,"latch":false}' % (topic, msg_type)).encode() + b'\0'
        self._send('__publish', cmd)

    def publish(self, topic, msg):
        self._send(topic, serialize_message(msg))


def tf(parent, child, pos_ruf, q_ruf, stamp):
    m = TransformStamped()
    m.header.frame_id, m.header.stamp, m.child_frame_id = parent, stamp, child
    p, q = flu_from_ruf(pos_ruf), flu_quat_from_ruf(q_ruf)
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, p)
    (m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w) = map(float, q)
    return m


def hand_poses_ruf(side, grip, wrist_flu, q_flu):
    """26 (position, rotation) in Unity space: synthetic hand placed at the wrist pose."""
    r = quat_matrix(q_flu)
    pts = synthetic_hand(grip, side) @ r.T + wrist_flu
    q_ruf = ruf_quat_from_flu(q_flu)
    return [(ruf_from_flu(p), q_ruf) for p in pts]


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--host', default='127.0.0.1')
    a.add_argument('--port', type=int, default=10000)
    a.add_argument('--ns', default='sobit_home')
    a.add_argument('--frame', default='base_footprint')
    a.add_argument('--hands', default='right', choices=['left', 'right', 'both', 'none'])
    a.add_argument('--rate', type=float, default=60.0)
    a.add_argument('--seconds', type=float, default=20.0)
    a.add_argument('--period', type=float, default=6.0, help='grip cycle [s]')
    a.add_argument('--untracked', default='', help='T0:T1 window [s] with empty hand arrays (tracking lost)')
    a.add_argument('--arm-enable', action='store_true', help='hold the arm enable axis (7, right grip) at 1')
    a.add_argument('--reach', type=float, default=0.05, help='wrist forward/back amplitude [m]')
    a.add_argument('--switch-ns', default='', help='T:NS change the namespace at T [s], as SetNamespace does')
    a.add_argument('--controllers', action='store_true', help='controllers follow the wrist path, triggers = grip')
    a.add_argument('--look', action='store_true', help='headset yaws +-0.4 rad (period 8 s) and dips 0.3 rad')
    a.add_argument('--palms', default='in', choices=['in', 'down'],
                   help='tracked hands: palms facing each other (thumbs up, as when collecting) or down')
    a.add_argument('--walk', action='store_true', help='walk to the table and once around it (overrides --look)')
    a.add_argument('--input', default='', help='T:hand|controller,... publish quest/teleop_input at T [s]')
    a.add_argument('--press', default='', help='T:IDX,... hold Joy button IDX for 0.3 s from T [s]')
    o = a.parse_args()

    link = Link(o.host, o.port)
    sides = {'both': ['left', 'right'], 'none': []}.get(o.hands, [o.hands])
    ns = o.ns

    def topics(n):
        pre = f'/{n}/' if n else '/'
        return pre + 'joy', {s: f'{pre}quest/hand/{s}/joints' for s in ('left', 'right')}

    def register(n):
        joy_t, hand_t = topics(n)
        link.register(joy_t, 'sensor_msgs/Joy')
        for t in hand_t.values():
            link.register(t, 'geometry_msgs/PoseArray')
        return joy_t, hand_t

    link.register('/tf', 'tf2_msgs/TFMessage')
    joy_t, hand_t = register(ns)
    input_t = f'/{ns}/quest/teleop_input' if ns else '/quest/teleop_input'
    link.register(input_t, 'std_msgs/String')
    inputs = [(float(x.split(':')[0]), x.split(':')[1]) for x in o.input.split(',') if x]
    presses = [(float(x.split(':')[0]), int(x.split(':')[1])) for x in o.press.split(',') if x]
    time.sleep(2.0)                                      # the app's registration gate (RegistrationDelaySeconds)

    lost = tuple(map(float, o.untracked.split(':'))) if o.untracked else None
    switch = (float(o.switch_ns.split(':')[0]), o.switch_ns.split(':', 1)[1]) if o.switch_ns else None
    joy = Joy(axes=[0.0] * 8, buttons=[0] * 7)
    if o.arm_enable:
        joy.axes[7] = 1.0
    empty = PoseArray()
    t0, n_sent = time.monotonic(), 0
    while (t := time.monotonic() - t0) < o.seconds:
        if switch and t >= switch[0] and ns != switch[1]:
            for s in ('left', 'right'):                  # old robot: "not tracked", then move (QuestHandPublisher)
                empty.header.frame_id = o.frame
                link.publish(hand_t[s], empty)
            ns = switch[1]
            joy_t, hand_t = register(ns)
            print(f'[fake_quest_app] t={t:.1f}s namespace -> {ns!r}', flush=True)
        now = time.time()
        stamp = joy.header.stamp
        stamp.sec, stamp.nanosec = int(now), int((now % 1) * 1e9)
        grip = 0.5 - 0.5 * math.cos(2 * math.pi * t / o.period)
        tracked = not (lost and lost[0] <= t < lost[1])
        q_hmd = (quat_from_yaw_pitch(0.4 * math.sin(2 * math.pi * t / 8), 0.3) if o.look else (0.0, 0.0, 0.0, 1.0))
        head = [0.0, 0.0, 1.2]
        if o.walk:
            bx, by, yaw = walk_pose(t)
            bob = 0.015 * math.sin(2 * math.pi * 1.8 * t) if 3.0 <= t < 36.0 else 0.0   # steps
            head = [bx + 0.08 * math.cos(yaw), by + 0.08 * math.sin(yaw), 1.5 + bob]
            q_hmd = quat_from_yaw_pitch(yaw, 0.45)
        tfs = [tf(o.frame, 'hmd_odom', ruf_from_flu(head), ruf_quat_from_flu(q_hmd), stamp)]
        for s in ('left', 'right'):
            sy = 1.0 if s == 'left' else -1.0
            if o.walk:   # hands in front of the body, turning with it
                fx, fy = 0.45 + o.reach * math.sin(2 * math.pi * t / 4), 0.18 * sy
                c = [bx + fx * math.cos(yaw) - fy * math.sin(yaw), by + fx * math.sin(yaw) + fy * math.cos(yaw), 0.95]
                qc = quat_from_yaw_pitch(yaw, 0.5)
            elif o.controllers:
                c = [0.55 + o.reach * math.sin(2 * math.pi * t / 4), 0.15 * sy, 0.85]
                qc = quat_from_yaw_pitch(0.2 * math.sin(2 * math.pi * t / 5), 0.5)
            else:
                c, qc = [0.35, 0.2 * sy, 0.9], (0.0, 0.0, 0.0, 1.0)
            tfs.append(tf(o.frame, f'{s}_controller_odom', ruf_from_flu(c), ruf_quat_from_flu(qc), stamp))
        if o.controllers:
            joy.axes[2] = joy.axes[6] = float(grip)
        joy.buttons = [1 if any(t0p <= t < t0p + 0.3 and b == i for t0p, b in presses) else 0 for i in range(7)]
        while inputs and t >= inputs[0][0]:
            link.publish(input_t, String(data=inputs[0][1]))
            print(f'[fake_quest_app] t={t:.1f}s input -> {inputs[0][1]}', flush=True)
            inputs.pop(0)
        for s in ('left', 'right'):
            msg = PoseArray()
            msg.header.frame_id, msg.header.stamp = o.frame, stamp
            sy = 1.0 if s == 'left' else -1.0
            wrist = np.array([0.4 + o.reach * math.sin(2 * math.pi * t / 4), 0.2 * sy, 0.9])
            q = quat_mul(quat_from_yaw_pitch(0.2 * math.sin(2 * math.pi * t / 5), 0.0), palm_roll(s, o.palms))
            if s in sides and tracked:
                for p_ruf, q_ruf in hand_poses_ruf(s, grip, wrist, q):
                    pose = Pose()
                    p, qq = flu_from_ruf(p_ruf), flu_quat_from_ruf(q_ruf)
                    pose.position.x, pose.position.y, pose.position.z = map(float, p)
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, qq)
                    msg.poses.append(pose)
                tfs.append(tf(o.frame, f'{s}_hand_odom', ruf_from_flu(wrist), ruf_quat_from_flu(q), stamp))
            link.publish(hand_t[s], msg)
        link.publish('/tf', TFMessage(transforms=tfs))
        joy.header.frame_id = o.frame
        link.publish(joy_t, joy)
        n_sent += 1
        time.sleep(max(0.0, 1.0 / o.rate - (time.monotonic() - t0 - t)))
    print(f'[fake_quest_app] sent {n_sent} frames in {o.seconds:.0f}s to {o.host}:{o.port}', flush=True)


if __name__ == '__main__':
    main()
