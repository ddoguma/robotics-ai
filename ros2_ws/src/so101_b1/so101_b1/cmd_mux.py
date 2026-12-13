"""Command mux: exactly one source drives the simulated SO-101 (R4 mode separation).

  /so101/cmd/waypoint --+
                        +--> [mode] --> /so101/joint_command
  /so101/cmd/teleop  ---+

Mode is switched with /so101/set_mode (std_srvs/SetBool: true=teleop, false=waypoint) and
announced on /so101/mode (latched String). Messages from the inactive source are dropped.
On entering teleop the command is blended from the current measured pose to the leader pose
over `teleop_ramp_s`, so the sim arm does not jump. On entering waypoint the arm holds its pose.
Switching is refused while a waypoint pick-and-place is running.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .common import (JOINTS, SRV_SET_MODE, TOPIC_CMD_TELEOP, TOPIC_CMD_WAYPOINT, TOPIC_JOINT_COMMAND,
                     TOPIC_JOINT_STATES, TOPIC_MODE, TOPIC_PNP_STATE, latched_qos)


class CmdMux(Node):
    def __init__(self):
        super().__init__("so101_cmd_mux")
        self.declare_parameter("initial_mode", "waypoint")
        self.declare_parameter("teleop_ramp_s", 1.5)
        self.pub = self.create_publisher(JointState, TOPIC_JOINT_COMMAND, 10)
        self.pub_mode = self.create_publisher(String, TOPIC_MODE, latched_qos())
        self.create_subscription(JointState, TOPIC_CMD_WAYPOINT, lambda m: self.on_cmd("waypoint", m), 10)
        self.create_subscription(JointState, TOPIC_CMD_TELEOP, lambda m: self.on_cmd("teleop", m), 10)
        self.create_subscription(JointState, TOPIC_JOINT_STATES, self.on_js, 10)
        self.create_subscription(String, TOPIC_PNP_STATE, self.on_pnp, latched_qos())
        self.create_service(SetBool, SRV_SET_MODE, self.on_set_mode)
        self.q_meas = None
        self.pnp_state = "IDLE"
        self.dropped = 0
        self.ramp_start = None
        self.ramp_from = None
        self.set_mode(self.get_parameter("initial_mode").value)

    def set_mode(self, mode):
        self.mode = mode
        self.pub_mode.publish(String(data=mode))
        now = self.get_clock().now().nanoseconds * 1e-9
        if mode == "teleop":
            self.ramp_start, self.ramp_from = now, (None if self.q_meas is None else self.q_meas.copy())
        elif self.q_meas is not None:  # waypoint: hold the current pose until the planner speaks
            self.send(JOINTS, self.q_meas)
        self.get_logger().info(f"mode = {mode}")

    def on_set_mode(self, req, res):
        want = "teleop" if req.data else "waypoint"
        if want == self.mode:
            res.success, res.message = True, f"already {want}"
        elif self.pnp_state != "IDLE":
            res.success, res.message = False, f"pick-and-place running ({self.pnp_state}); refused"
        else:
            self.set_mode(want)
            res.success, res.message = True, f"mode -> {want}"
        return res

    def on_js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            self.q_meas = np.array([d[j] for j in JOINTS])

    def on_pnp(self, msg):
        self.pnp_state = msg.data

    def on_cmd(self, source, msg):
        if source != self.mode:
            self.dropped += 1
            if self.dropped % 200 == 1:
                self.get_logger().warn(f"dropping {source} commands while mode={self.mode} (x{self.dropped})")
            return
        names, q = list(msg.name), np.array(msg.position, float)
        if source == "teleop" and self.ramp_start is not None and self.ramp_from is not None:
            a = (self.get_clock().now().nanoseconds * 1e-9 - self.ramp_start) / self.get_parameter("teleop_ramp_s").value
            if a >= 1.0:
                self.ramp_start = None
            else:
                base = dict(zip(JOINTS, self.ramp_from))
                q = np.array([base.get(n, v) * (1 - a) + v * a for n, v in zip(names, q)])
        self.send(names, q)

    def send(self, names, q):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(names)
        m.position = [float(v) for v in q]
        self.pub.publish(m)


def main():
    rclpy.init()
    n = CmdMux()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
