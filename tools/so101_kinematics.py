#!/usr/bin/env python3
"""SO-101 forward / inverse kinematics straight from the URDF (numpy only).

Used offline to turn Cartesian pick/place poses into joint-space waypoints
(Part B-1, R3). The chain is base_link -> gripper_frame_link, i.e. the five arm
joints shoulder_pan .. wrist_roll. The gripper joint does not move the TCP.

    python3 tools/so101_kinematics.py --fk 0 0 0 0 0
    python3 tools/so101_kinematics.py --ik 0.25 0.0 0.05
"""
import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path(__file__).resolve().parent.parent / "assets" / "so101" / "so101_new_calib.urdf"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
TIP_LINK = "gripper_frame_link"


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis, q):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def homog(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


class SO101:
    def __init__(self, urdf=URDF):
        root = ET.parse(urdf).getroot()
        joints = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
            ax = j.find("axis")
            lim = j.find("limit")
            joints[j.find("child").get("link")] = {
                "name": j.get("name"),
                "type": j.get("type"),
                "parent": j.find("parent").get("link"),
                "T": homog(rpy_to_R(*rpy), xyz),
                "axis": [float(v) for v in ax.get("xyz").split()] if ax is not None else [0, 0, 1],
                "lower": float(lim.get("lower")) if lim is not None else -math.inf,
                "upper": float(lim.get("upper")) if lim is not None else math.inf,
            }
        chain = []
        link = TIP_LINK
        while link in joints:
            chain.append(joints[link])
            link = joints[link]["parent"]
        self.chain = list(reversed(chain))
        self.all_joints = {v["name"]: v for v in joints.values()}
        self.limits = np.array([[self.all_joints[n]["lower"], self.all_joints[n]["upper"]] for n in ARM_JOINTS])

    def fk(self, q):
        """q: 5 arm joint angles [rad] -> 4x4 pose of gripper_frame_link in base_link."""
        T = np.eye(4)
        qmap = dict(zip(ARM_JOINTS, q))
        for j in self.chain:
            T = T @ j["T"]
            if j["type"] in ("revolute", "continuous"):
                T = T @ homog(axis_angle(j["axis"], qmap[j["name"]]), [0, 0, 0])
        return T

    def ik(self, target_pos, q0=None, approach=(0, 0, -1), w_dir=0.05, iters=400, wrist_roll=0.0):
        """Damped least squares on position + tool-axis direction.

        approach: desired world direction of the TCP z axis (default: pointing down).
        wrist_roll is held fixed (it only spins the jaw about the approach axis).
        Returns (q[5], pos_err[m], dir_err[rad]).
        """
        q = np.array(q0 if q0 is not None else [0.0, 0.0, 0.0, 0.0, wrist_roll], float)
        q[4] = wrist_roll
        target_pos = np.asarray(target_pos, float)
        approach = np.asarray(approach, float) / np.linalg.norm(approach)
        lam = 1e-3
        free = [0, 1, 2, 3]

        def residual(qq):
            T = self.fk(qq)
            return np.concatenate([target_pos - T[:3, 3], w_dir * (approach - T[:3, 2])])

        for _ in range(iters):
            r = residual(q)
            if np.linalg.norm(r[:3]) < 1e-4 and np.linalg.norm(r[3:]) / w_dir < 1e-3:
                break
            J = np.zeros((6, len(free)))
            eps = 1e-6
            for k, i in enumerate(free):
                dq = q.copy()
                dq[i] += eps
                J[:, k] = -(residual(dq) - r) / eps
            dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), r)
            q[free] += dq
            q[free] = np.clip(q[free], self.limits[free, 0], self.limits[free, 1])
        T = self.fk(q)
        pos_err = float(np.linalg.norm(target_pos - T[:3, 3]))
        dir_err = float(math.acos(np.clip(T[:3, 2] @ approach, -1, 1)))
        return q, pos_err, dir_err

    def ik_best(self, target_pos, q0=None, **kw):
        """Run ik() from the given seed plus a few fixed seeds; keep the most accurate solution,
        preferring the one closest to q0 among equally accurate ones (smooth joint-space motion)."""
        seeds = [q0] if q0 is not None else []
        pan = math.atan2(-target_pos[1], target_pos[0])  # +shoulder_pan turns the arm toward -y
        seeds += [[pan, s, e, w, 0.0] for s in (-0.8, 0.0, 0.6) for e in (-0.5, 0.4, 1.0) for w in (0.6, 1.2)]
        best = None
        for s in seeds:
            q, pe, de = self.ik(target_pos, q0=s, **kw)
            ok = pe < 1e-3 and de < math.radians(1.0)
            dist = float(np.linalg.norm(q[:4] - np.asarray(q0)[:4])) if q0 is not None else 0.0
            key = (not ok, pe + 0.01 * de if not ok else dist)
            if best is None or key < best[0]:
                best = (key, q, pe, de)
        return best[1], best[2], best[3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fk", nargs=5, type=float, metavar="Q")
    ap.add_argument("--ik", nargs=3, type=float, metavar=("X", "Y", "Z"))
    a = ap.parse_args()
    arm = SO101()
    np.set_printoptions(precision=4, suppress=True)
    if a.fk:
        T = arm.fk(a.fk)
        print("pos", T[:3, 3], "\nz-axis", T[:3, 2], "\nx-axis", T[:3, 0])
    if a.ik:
        q, pe, de = arm.ik(a.ik)
        print("q[rad]", q, "\nq[deg]", np.degrees(q), f"\npos_err {pe*1000:.2f} mm, dir_err {math.degrees(de):.2f} deg")


if __name__ == "__main__":
    main()
