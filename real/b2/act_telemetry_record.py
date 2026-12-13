"""lerobot-record wrapper (does NOT modify the LeRobot install).

Logs per-motor voltage / current / load every control step to TELEMETRY_CSV so that a power
brownout can be traced to the motor drawing the current. Optional TORQUE_LIMIT (0-1000) caps motor torque.
"""
import os
import sys
import time

import cv2

from lerobot.robots.so101_follower.so101_follower import SO101Follower

CSV = os.environ["TELEMETRY_CSV"]
TLIM = os.environ.get("TORQUE_LIMIT")
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
_f = open(CSV, "w", buffering=1)
_f.write("t," + ",".join(f"{k}_{n}" for k in ("pos", "V", "I", "load") for n in NAMES) + "\n")
_t0 = time.time()
# Own copy of camera frames + sent actions: LeRobot deletes its frame images when a run ends with an exception.
FRAMES = CSV.replace(".telemetry.csv", "") + ".frames"
os.makedirs(FRAMES, exist_ok=True)
_fa = open(CSV.replace(".telemetry.csv", "") + ".action.csv", "w", buffering=1)
_fa.write("t," + ",".join(NAMES) + "\n")
_n = 0
_orig_act = SO101Follower.send_action
_orig_obs = SO101Follower.get_observation
_orig_conf = SO101Follower.configure


def _mag(v, bit):
    return v if v < 0 else (-(v & ((1 << bit) - 1)) if v & (1 << bit) else v)


def get_observation(self):
    obs = _orig_obs(self)
    row = ["%.3f" % (time.time() - _t0)] + ["%.1f" % obs[f"{n}.pos"] for n in NAMES]
    try:
        v = self.bus.sync_read("Present_Voltage", normalize=False)
        i = self.bus.sync_read("Present_Current", normalize=False)
        ld = self.bus.sync_read("Present_Load", normalize=False)
        row += ["%.1f" % (v[n] / 10) for n in NAMES]
        row += ["%.0f" % (_mag(i[n], 15) * 6.5) for n in NAMES]  # mA
        row += ["%.1f" % (_mag(ld[n], 10) / 10) for n in NAMES]  # % of max torque
    except Exception as e:  # telemetry must never stop the run
        row += ["ERR:" + type(e).__name__]
    _f.write(",".join(row) + "\n")
    global _n
    try:
        for k, img in obs.items():
            if getattr(img, "ndim", 0) == 3:
                cv2.imwrite(f"{FRAMES}/{k}_{_n:05d}.jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    except Exception as e:  # recording must never stop the run
        print("[telemetry] frame save failed:", e, flush=True)
    _n += 1
    return obs


def send_action(self, action):
    try:
        _fa.write("%.3f," % (time.time() - _t0) + ",".join("%.1f" % float(action[f"{n}.pos"]) for n in NAMES) + "\n")
    except Exception:
        pass
    return _orig_act(self, action)


def configure(self):
    _orig_conf(self)
    if TLIM:
        for m in self.bus.motors:
            self.bus.write("Torque_Limit", m, int(TLIM), normalize=False)
        print(f"[telemetry] Torque_Limit={TLIM}", flush=True)


SO101Follower.get_observation = get_observation
SO101Follower.configure = configure
SO101Follower.send_action = send_action

from lerobot.scripts.lerobot_record import main  # noqa: E402

sys.argv[0] = "lerobot-record"
main()
