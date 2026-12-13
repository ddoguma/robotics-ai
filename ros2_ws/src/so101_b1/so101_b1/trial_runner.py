"""Repeat the Part B-1 pick-and-place test (R3, 시험 ID B-01..) and log everything.

Each trial: waypoint mode -> /so101/sim/reset (arm home, cube at start) -> /so101/pick_place ->
wait for /mission/loaded -> wait `settle_s` with the jaws open -> judge from the ground-truth cube pose.
Success = cube centre inside the bin's inner area and resting on its floor after the gripper opened.

Writes into out_dir:
  b1_trials.csv          one row per trial (the 시험 기록표)
  B-0N_joints.csv        joint command + measured joint state log at 60 Hz (관절 명령 로그)
"""
import csv
import math
import os
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from .common import (JOINTS, SRV_PICK_PLACE, SRV_SET_MODE, SRV_SIM_RESET, TOPIC_CUBE_POSE, TOPIC_JOINT_COMMAND,
                     TOPIC_JOINT_STATES, TOPIC_LOADED, TOPIC_PNP_STATE, default_config, latched_qos)


class TrialRunner(Node):
    def __init__(self):
        super().__init__("so101_b1_trial_runner")
        self.declare_parameter("n_trials", 3)
        self.declare_parameter("first_id", 1)
        self.declare_parameter("settle_s", 2.0)
        self.declare_parameter("timeout_s", 60.0)
        self.declare_parameter("scene_file", default_config("b1_scene.yaml"))
        self.declare_parameter("out_dir", os.path.expanduser("~/b1_logs"))
        self.scene = yaml.safe_load(open(self.get_parameter("scene_file").value))
        self.out = self.get_parameter("out_dir").value
        os.makedirs(self.out, exist_ok=True)
        self.cube = None
        self.js = None
        self.cmd = None
        self.loaded = None
        self.pnp_state = "IDLE"
        self.log_rows = None
        self.create_subscription(PoseStamped, TOPIC_CUBE_POSE, self.on_cube, 10)
        self.create_subscription(JointState, TOPIC_JOINT_STATES, self.on_js, 10)
        self.create_subscription(JointState, TOPIC_JOINT_COMMAND, self.on_cmd, 10)
        self.create_subscription(Bool, TOPIC_LOADED, self.on_loaded, 10)
        self.create_subscription(String, TOPIC_PNP_STATE, lambda m: setattr(self, "pnp_state", m.data), latched_qos())
        self.cli_mode = self.create_client(SetBool, SRV_SET_MODE)
        self.cli_reset = self.create_client(Trigger, SRV_SIM_RESET)
        self.cli_pnp = self.create_client(Trigger, SRV_PICK_PLACE)

    # ---- callbacks
    def on_cube(self, m):
        p = m.pose.position
        self.cube = (p.x, p.y, p.z)

    def on_cmd(self, m):
        d = dict(zip(m.name, m.position))
        self.cmd = [d.get(j, float("nan")) for j in JOINTS]

    def on_js(self, m):
        d = dict(zip(m.name, m.position))
        self.js = [d.get(j, float("nan")) for j in JOINTS]
        if self.log_rows is not None:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.log_rows.append([f"{t:.3f}", self.pnp_state] + [f"{v:.5f}" for v in (self.cmd or [float("nan")] * 6)]
                                 + [f"{v:.5f}" for v in self.js] + [f"{v:.4f}" for v in (self.cube or (0, 0, 0))])

    def on_loaded(self, m):
        self.loaded = m.data

    # ---- helpers
    def spin_for(self, sec, until=None):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if until and until():
                return True
        return False

    def call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"service {cli.srv_name} not available")
        fut = cli.call_async(req)
        while not fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result()

    def judge(self):
        b = self.scene["bin"]
        half = self.scene["cube"]["size"] / 2
        cx, cy = b["center_xy"]
        ix, iy = b["inner_size"]
        x, y, z = self.cube
        dx, dy = x - cx, y - cy
        inside_xy = abs(dx) <= ix / 2 and abs(dy) <= iy / 2
        on_floor = b["floor_z"] - 0.005 <= z - half <= b["floor_z"] + 0.01
        start = self.scene["cube"]["pos"]
        if inside_xy and on_floor:
            return True, "", dx, dy
        if math.dist((x, y), start[:2]) < 0.01:
            reason = "파지 실패 (큐브가 시작 위치에 남음)"
        elif not inside_xy:
            reason = "운반 중 낙하 또는 적재함 밖에 놓임"
        else:
            reason = "적재함 안이지만 바닥에 안착하지 않음"
        return False, reason, dx, dy

    def run(self):
        n = self.get_parameter("n_trials").value
        first = self.get_parameter("first_id").value
        self.get_logger().info("waiting for sim topics...")
        if not self.spin_for(30.0, until=lambda: self.cube is not None and self.js is not None):
            raise RuntimeError("no /so101/joint_states or cube pose: is the Isaac Sim scene running?")
        path = os.path.join(self.out, "b1_trials.csv")
        new = not os.path.exists(path)
        f = open(path, "a", newline="")
        w = csv.writer(f)
        if new:
            w.writerow(["test_id", "initial_condition", "expected", "loaded_signal", "duration_s",
                        "cube_final_x", "cube_final_y", "cube_final_z", "err_to_bin_centre_mm",
                        "gripper_final_deg", "success", "failure_reason"])
        n_ok = 0
        for k in range(first, first + n):
            tid = f"B-{k:02d}"
            print(self.call(self.cli_mode, SetBool.Request(data=False)).message, flush=True)
            self.call(self.cli_reset, Trigger.Request())
            self.spin_for(2.0)
            self.loaded = None
            self.log_rows = []
            t0 = time.time()
            r = self.call(self.cli_pnp, Trigger.Request())
            if not r.success:
                raise RuntimeError(f"pick_place refused: {r.message}")
            got = self.spin_for(self.get_parameter("timeout_s").value, until=lambda: self.loaded is not None)
            dur = time.time() - t0
            self.spin_for(self.get_parameter("settle_s").value)
            ok, reason, dx, dy = self.judge()
            if not got:
                ok, reason = False, "시간 초과 (/mission/loaded 미수신)"
            n_ok += ok
            x, y, z = self.cube
            row = [tid, "고정 초기 자세(home)·큐브 고정 위치", "경로점으로 큐브를 적재함에 놓음",
                   self.loaded, f"{dur:.1f}", f"{x:.4f}", f"{y:.4f}", f"{z:.4f}",
                   f"{1000*math.hypot(dx, dy):.1f}", f"{math.degrees(self.js[5]):.1f}",
                   "성공" if ok else "실패", reason]
            w.writerow(row)
            f.flush()
            with open(os.path.join(self.out, f"{tid}_joints.csv"), "w", newline="") as jf:
                jw = csv.writer(jf)
                jw.writerow(["t", "waypoint"] + [f"cmd_{j}" for j in JOINTS] + [f"state_{j}" for j in JOINTS]
                            + ["cube_x", "cube_y", "cube_z"])
                jw.writerows(self.log_rows)
            self.log_rows = None
            print(f"[{tid}] {'SUCCESS' if ok else 'FAIL'} cube=({x:.3f},{y:.3f},{z:.3f}) "
                  f"err={1000*math.hypot(dx, dy):.1f}mm dur={dur:.1f}s {reason}", flush=True)
        f.close()
        print(f"RESULT {n_ok}/{n} success; logs in {self.out}", flush=True)


def main():
    rclpy.init()
    n = TrialRunner()
    try:
        n.run()
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
