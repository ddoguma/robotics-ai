#!/usr/bin/env python3
"""Generate the joint-space pick-and-place waypoint table from the scene layout (IK).

Reads ros2_ws/src/so101_b1/config/b1_scene.yaml, solves IK for each Cartesian key pose
(TCP pointing straight down) and writes ros2_ws/src/so101_b1/config/waypoints.yaml.
The table is also printed as Markdown for the report (경로점 표).

    python3 tools/gen_waypoints.py            # writes waypoints.yaml + prints table
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from so101_kinematics import ARM_JOINTS, SO101  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
CFG = REPO / "ros2_ws/src/so101_b1/config"


def roll_for_alignment(kin, q, target_yaw=0.0):
    """wrist_roll that turns the jaw closing axis (TCP x) parallel to the cube faces (90 deg symmetric)."""
    best = None
    for r in np.radians(np.arange(-150, 151, 0.5)):
        qq = q.copy()
        qq[4] = r
        x = kin.fk(qq)[:3, 0]
        yaw = math.atan2(x[1], x[0])
        err = abs(((yaw - target_yaw) + math.pi / 4) % (math.pi / 2) - math.pi / 4)
        score = err + 0.01 * abs(r)
        if best is None or score < best[0]:
            best = (score, r, err)
    return best[1], best[2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=str(CFG / "b1_scene.yaml"))
    ap.add_argument("--out", default=str(CFG / "waypoints.yaml"))
    ap.add_argument("--finger-offset", type=float, default=0.0135,
                    help="cube centre sits this far along -TCP x from the TCP (TCP = fixed-jaw inner face; half cube + 1 mm) [m]")
    ap.add_argument("--grasp-tcp-z", type=float, default=0.010,
                    help="TCP height at grasp; fixed-jaw tip is 6.3 mm below the TCP -> ~4 mm above the floor [m]")
    ap.add_argument("--approach-dz", type=float, default=0.05, help="pre-grasp height above grasp [m]")
    ap.add_argument("--lift-z", type=float, default=0.10, help="TCP height while carrying [m]")
    ap.add_argument("--release-dz", type=float, default=0.012, help="cube-bottom clearance over the bin floor at release [m]")
    ap.add_argument("--open-deg", type=float, default=60.0)
    ap.add_argument("--close-deg", type=float, default=-10.0, help="closing target; below contact so the drive squeezes")
    a = ap.parse_args()

    sc = yaml.safe_load(open(a.scene))
    kin = SO101()
    cube = np.array(sc["cube"]["pos"])
    half = sc["cube"]["size"] / 2
    bx, by = sc["bin"]["center_xy"]
    fz = sc["bin"]["floor_z"]
    tcp_minus_cube_z = a.grasp_tcp_z - cube[2]
    place_cube = np.array([bx, by, fz + a.release_dz + half])

    def solve_offset(centre_xy, tcp_z, q0, roll=None, relaxed=False):
        """TCP target = cube centre shifted by finger_offset along the jaw-closing axis (TCP x)."""
        p = np.array([centre_xy[0], centre_xy[1], tcp_z])
        q = q0
        for _ in range(4):
            kw = {"w_dir": 0.01} if relaxed else {}
            if roll is not None:
                kw["wrist_roll"] = roll
            q, pe, de = kin.ik_best(p, q0=q, **kw)
            if roll is None:
                roll, _ = roll_for_alignment(kin, q)
                continue
            x = kin.fk(q)[:3, 0]
            p = np.array([centre_xy[0] + a.finger_offset * x[0], centre_xy[1] + a.finger_offset * x[1], tcp_z])
        ok = pe <= 2e-3 and de <= math.radians(40 if relaxed else 3)
        return q, p, pe, de, ok

    sol, poses = {}, {}
    q, p, pe, de, ok = solve_offset(cube[:2], a.grasp_tcp_z, None)
    r_grasp = q[4]
    plan = [
        ("grasp", cube[:2], a.grasp_tcp_z, False),
        ("pre_grasp", cube[:2], a.grasp_tcp_z + a.approach_dz, False),
        ("lift", cube[:2], a.lift_z, True),
        ("place", place_cube[:2], place_cube[2] + tcp_minus_cube_z, False),
        ("above_bin", place_cube[:2], a.lift_z, True),
        ("retreat", place_cube[:2], a.lift_z, True),
    ]
    q_prev = q
    for k, c_xy, z, relaxed in plan:
        q, p, pe, de, ok = solve_offset(c_xy, z, q_prev, roll=r_grasp, relaxed=relaxed)
        if not ok:
            raise SystemExit(f"IK failed for {k} at {p}: pos_err={pe*1000:.1f}mm dir_err={math.degrees(de):.1f}deg")
        sol[k], poses[k] = (q, pe, de), p
        q_prev = q
    x = kin.fk(sol["grasp"][0])[:3, 0]
    e_grasp = abs(((math.atan2(x[1], x[0])) + math.pi / 4) % (math.pi / 2) - math.pi / 4)
    poses = {k: poses[k] for k in ("pre_grasp", "grasp", "lift", "above_bin", "place", "retreat")}

    home = [0.0, -40.0, 30.0, 70.0, 0.0, 5.0]
    g_open, g_close = a.open_deg, a.close_deg

    def deg(k, g):
        return [round(float(v), 2) for v in np.degrees(sol[k][0])] + [g]

    # (name, joint target [deg], move duration [s], hold after [s], note)
    seq = [
        ("home", home, 2.0, 0.3, "start / safe pose"),
        ("open", home[:5] + [g_open], 0.8, 0.2, "open jaws"),
        ("pre_grasp", deg("pre_grasp", g_open), 2.0, 0.3, f"{a.approach_dz*100:.0f} cm above cube"),
        ("grasp", deg("grasp", g_open), 1.5, 0.5, "descend around cube"),
        ("close", deg("grasp", g_close), 1.0, 0.8, "close jaws (squeeze)"),
        ("lift", deg("lift", g_close), 1.5, 0.3, "lift"),
        ("above_bin", deg("above_bin", g_close), 2.5, 0.3, "carry over cargo bin"),
        ("place", deg("place", g_close), 1.5, 0.5, "lower into bin"),
        ("release", deg("place", g_open), 0.8, 0.8, "open jaws"),
        ("retreat", deg("retreat", g_open), 1.2, 0.2, "move up clear of cube"),
        ("home_end", home, 2.0, 0.0, "back to home"),
    ]
    out = {
        "units": "deg (converted to rad by the node); duration/hold in s",
        "joint_names": ARM_JOINTS + ["gripper"],
        "interpolation": "cubic (zero end velocity) between consecutive waypoints",
        "generated_from": {"scene": str(Path(a.scene).relative_to(REPO)), "cartesian_targets": {k: [round(float(x), 4) for x in v] for k, v in poses.items()}},
        "waypoints": [{"name": n, "q_deg": [float(x) for x in q], "duration": d, "hold": h, "note": note} for n, q, d, h, note in seq],
    }
    Path(a.out).write_text("# Generated by tools/gen_waypoints.py — edit the scene or flags and regenerate.\n" + yaml.safe_dump(out, sort_keys=False, allow_unicode=True))
    print(f"wrote {a.out}\n")
    print(f"jaw alignment error at grasp: {math.degrees(e_grasp):.2f} deg\n")
    print("| # | 경로점 | TCP 목표 [m] | " + " | ".join(ARM_JOINTS + ["gripper"]) + " | 이동[s] | 정지[s] |")
    print("|---|---|---|" + "---|" * 6 + "---|---|")
    for i, (n, q, d, h, _) in enumerate(seq, 1):
        key = n if n in poses else {"close": "grasp", "release": "place"}.get(n)
        tgt = "(" + ", ".join(f"{v:.3f}" for v in poses[key]) + ")" if key else "-"
        print(f"| {i} | {n} | {tgt} | " + " | ".join(f"{v:.1f}" for v in q) + f" | {d} | {h} |")


if __name__ == "__main__":
    main()
