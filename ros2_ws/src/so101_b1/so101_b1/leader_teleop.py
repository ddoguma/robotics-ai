"""Leader-arm teleoperation of the simulated SO-101 (R4).

Reads the real SO-101 leader arm through LeRobot (calibrated, degrees mode) and publishes
joint targets [rad] on /so101/cmd/teleop. The mux forwards them only in "teleop" mode.

Conversion per arm joint i (config/leader_map.yaml):
    deg_i  = (raw_i - mid_i) * 360 / 4096        # LeRobot calibration, mid_i = (range_min_i + range_max_i)/2
    rad_i  = sign_i * deg_i * pi/180 + offset_i   # sign/offset align the leader with the sim joint frame
Gripper: LeRobot gives 0 (closed) .. 100 (open)
    rad_g  = (closed_deg + (open_deg - closed_deg) * pct/100) * pi/180

backend:=lerobot  real leader arm (needs `pip install lerobot` in the same Python as rclpy)
backend:=sine     no hardware: slow sine motion, for testing the mux / sim pipeline
backend:=udp      real leader arm read on another machine (tools/leader_stream.py) and sent here as
                  JSON datagrams {"shoulder_pan": deg, ..., "gripper": pct} on udp_port
"""
import json
import math
import socket
import time

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .common import JOINTS, TOPIC_CMD_TELEOP, default_config

ARM = JOINTS[:5]


def make_lerobot_leader(port, leader_id):
    try:
        from lerobot.teleoperators.so101_leader import SO101Leader, SO101LeaderConfig
    except ImportError:
        from lerobot.common.teleoperators.so101_leader import SO101Leader, SO101LeaderConfig  # older layout
    kw = {"port": port, "id": leader_id}
    if "use_degrees" in getattr(SO101LeaderConfig, "__dataclass_fields__", {}):
        kw["use_degrees"] = True
    else:
        raise RuntimeError("this LeRobot version has no use_degrees option; upgrade LeRobot")
    leader = SO101Leader(SO101LeaderConfig(**kw))
    leader.connect(calibrate=False)  # use the calibration file made with `lerobot-calibrate`
    return leader


class LeaderTeleop(Node):
    def __init__(self):
        super().__init__("so101_leader_teleop")
        self.declare_parameter("backend", "lerobot")
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("leader_id", "my_leader")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("udp_port", 9870)
        self.declare_parameter("map_file", default_config("leader_map.yaml"))
        self.map = yaml.safe_load(open(self.get_parameter("map_file").value))
        self.backend = self.get_parameter("backend").value
        self.pub = self.create_publisher(JointState, TOPIC_CMD_TELEOP, 10)
        self.leader = None
        if self.backend == "lerobot":
            self.leader = make_lerobot_leader(self.get_parameter("port").value, self.get_parameter("leader_id").value)
        elif self.backend == "udp":
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("127.0.0.1", self.get_parameter("udp_port").value))
            self.sock.setblocking(False)
            self.last = None
        elif self.backend != "sine":
            raise ValueError("backend must be lerobot, udp or sine")
        self.t0 = time.time()
        self.n = 0
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.tick)
        self.get_logger().info(f"leader teleop backend={self.backend} -> {TOPIC_CMD_TELEOP}")

    def read_leader_deg(self):
        """Returns ({joint: deg} for the 5 arm joints, gripper percent 0..100)."""
        if self.backend == "sine":
            t = time.time() - self.t0
            arm = {"shoulder_pan": 30 * math.sin(0.4 * t), "shoulder_lift": -30 + 15 * math.sin(0.3 * t),
                   "elbow_flex": 30 + 15 * math.sin(0.35 * t), "wrist_flex": 60 + 20 * math.sin(0.5 * t),
                   "wrist_roll": 40 * math.sin(0.6 * t)}
            return arm, 50 + 50 * math.sin(0.8 * t)
        if self.backend == "udp":
            try:
                while True:  # drain the socket, keep the newest sample
                    self.last = json.loads(self.sock.recv(4096))
            except BlockingIOError:
                pass
            if self.last is None:
                raise RuntimeError("no leader data received yet")
            return {j: float(self.last[j]) for j in ARM}, float(self.last["gripper"])
        a = self.leader.get_action()  # {"shoulder_pan.pos": deg, ..., "gripper.pos": 0..100}
        return {j: float(a[f"{j}.pos"]) for j in ARM}, float(a["gripper.pos"])

    def tick(self):
        try:
            arm_deg, grip_pct = self.read_leader_deg()
        except Exception as e:  # a USB glitch must not kill teleop; the sim just holds
            self.get_logger().warn(f"leader read failed: {e}", throttle_duration_sec=2.0)
            return
        m = self.map
        q = [m["sign"][j] * math.radians(arm_deg[j]) + math.radians(m["offset_deg"][j]) for j in ARM]
        g = m["gripper"]
        pct = min(max(grip_pct, 0.0), 100.0)
        q.append(math.radians(g["closed_deg"] + (g["open_deg"] - g["closed_deg"]) * pct / 100.0))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = q
        self.pub.publish(msg)
        self.n += 1
        if self.n % 150 == 1:
            self.get_logger().info("leader deg " + " ".join(f"{j[:6]}={arm_deg[j]:6.1f}" for j in ARM) + f" grip={grip_pct:5.1f}%")

    def destroy_node(self):
        if self.leader is not None:
            try:
                self.leader.disconnect()
            except Exception:
                pass
        super().destroy_node()


def main():
    rclpy.init()
    n = LeaderTeleop()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
