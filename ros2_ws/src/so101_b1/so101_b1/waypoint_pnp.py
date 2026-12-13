"""Waypoint pick-and-place for the simulated SO-101 (R3).

Plays the joint-space waypoint table (config/waypoints.yaml) with cubic interpolation
(zero velocity at every waypoint) and publishes the targets on /so101/cmd/waypoint.

Start:   service /so101/pick_place (std_srvs/Trigger)  or  topic /mission/load_start (std_msgs/Empty)
Done:    /mission/loaded (std_msgs/Bool) True when the table finished, False when aborted.

Duplicate / out-of-state signals are ignored: a start request is accepted only while IDLE and
in "waypoint" mode, and at most once per `min_restart_interval` seconds after the previous run.
If the mode switches to teleop during a run, the run aborts and /mission/loaded False is sent.
"""
import math

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from .common import (JOINTS, SRV_PICK_PLACE, TOPIC_CMD_WAYPOINT, TOPIC_JOINT_STATES, TOPIC_LOAD_START,
                     TOPIC_LOADED, TOPIC_MODE, TOPIC_PNP_STATE, default_config, latched_qos)


def cubic(q0, q1, T, t):
    """Cubic polynomial with zero end velocities: q(t) = q0 + (q1-q0)(3s^2 - 2s^3), s = t/T."""
    s = min(max(t / T, 0.0), 1.0)
    return q0 + (q1 - q0) * (3 * s * s - 2 * s * s * s)


class WaypointPnP(Node):
    def __init__(self):
        super().__init__("so101_waypoint_pnp")
        self.declare_parameter("waypoints_file", default_config("waypoints.yaml"))
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("max_joint_vel_deg", 120.0)  # cubic peak velocity = 1.5*dq/T
        self.declare_parameter("min_restart_interval", 2.0)
        self.load_table(self.get_parameter("waypoints_file").value)

        self.pub_cmd = self.create_publisher(JointState, TOPIC_CMD_WAYPOINT, 10)
        self.pub_loaded = self.create_publisher(Bool, TOPIC_LOADED, 10)
        self.pub_state = self.create_publisher(String, TOPIC_PNP_STATE, latched_qos())
        self.create_subscription(JointState, TOPIC_JOINT_STATES, self.on_js, 10)
        self.create_subscription(String, TOPIC_MODE, self.on_mode, latched_qos())
        self.create_subscription(Empty, TOPIC_LOAD_START, self.on_load_start, 10)
        self.create_service(Trigger, SRV_PICK_PLACE, self.on_srv)

        self.q_meas = None
        self.mode = "waypoint"
        self.running = False
        self.segments = []
        self.t_run = 0.0
        self.last_end = -1e9
        self.dt = 1.0 / self.get_parameter("rate_hz").value
        self.create_timer(self.dt, self.tick)
        self.set_state("IDLE")
        self.get_logger().info(f"{len(self.table)} waypoints loaded; waiting for {SRV_PICK_PLACE} or {TOPIC_LOAD_START}")

    def load_table(self, path):
        data = yaml.safe_load(open(path))
        names = data["joint_names"]
        if names != JOINTS:
            raise ValueError(f"waypoint joint order {names} != {JOINTS}")
        self.table = [(w["name"], np.radians(w["q_deg"]), float(w["duration"]), float(w["hold"])) for w in data["waypoints"]]

    def set_state(self, s):
        self.state = s
        self.pub_state.publish(String(data=s))

    def on_js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            self.q_meas = np.array([d[j] for j in JOINTS])

    def on_mode(self, msg):
        self.mode = msg.data
        if self.running and self.mode != "waypoint":
            self.finish(False, f"mode changed to {self.mode}")

    def on_load_start(self, _msg):
        ok, why = self.try_start()
        self.get_logger().info(f"{TOPIC_LOAD_START}: {'started' if ok else 'ignored (' + why + ')'}")

    def on_srv(self, _req, res):
        res.success, res.message = self.try_start()
        return res

    def try_start(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.running:
            return False, "already running"
        if self.mode != "waypoint":
            return False, f"mode is {self.mode}, switch to waypoint first"
        if self.q_meas is None:
            return False, f"no {TOPIC_JOINT_STATES} yet"
        since = now - self.last_end
        if since < 0:  # sim clock jumped back (Isaac Sim restarted): forget the previous run
            self.last_end = -1e9
        elif since < self.get_parameter("min_restart_interval").value:
            return False, "too soon after previous run"
        vmax = math.radians(self.get_parameter("max_joint_vel_deg").value)
        segs, q_prev = [], self.q_meas.copy()
        for name, q, T, hold in self.table:
            T = max(T, 1.5 * float(np.max(np.abs(q - q_prev))) / vmax)  # respect joint speed limit
            segs.append((name, q_prev, q, T, hold))
            q_prev = q
        self.segments = segs
        self.t_run = 0.0
        self.running = True
        self.get_logger().info("pick-and-place started: " + " -> ".join(s[0] for s in segs))
        return True, "started"

    def finish(self, ok, why=""):
        self.running = False
        self.last_end = self.get_clock().now().nanoseconds * 1e-9
        self.pub_loaded.publish(Bool(data=ok))
        self.set_state("IDLE")
        self.get_logger().info(f"pick-and-place {'done' if ok else 'aborted: ' + why}; published {TOPIC_LOADED}={ok}")

    def tick(self):
        if not self.running:
            return
        self.t_run += self.dt
        t = self.t_run
        for name, q0, q1, T, hold in self.segments:
            if t <= T + hold:
                q = cubic(q0, q1, T, t)
                if self.state != name:
                    self.set_state(name)
                break
            t -= T + hold
        else:
            q = self.segments[-1][2]
            self.publish(q)
            self.finish(True)
            return
        self.publish(q)

    def publish(self, q):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = JOINTS
        m.position = [float(v) for v in q]
        self.pub_cmd.publish(m)


def main():
    rclpy.init()
    n = WaypointPnP()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
