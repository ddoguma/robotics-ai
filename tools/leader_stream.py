"""Read the real SO-101 leader arm with LeRobot and print one JSON line per sample (degrees, gripper %).

Runs on the machine the leader arm is plugged into. Pipe the lines to tools/udp_forward.py on the
Isaac Sim machine (leader_teleop backend:=udp), e.g. over ssh:
    ssh jetson python leader_stream.py /dev/ttyACM0 leader | ssh simpc python3 tools/udp_forward.py
"""
import json
import sys
import time

from lerobot.teleoperators.so101_leader import SO101Leader, SO101LeaderConfig

port, leader_id = sys.argv[1], sys.argv[2]
rate = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
leader = SO101Leader(SO101LeaderConfig(port=port, id=leader_id, use_degrees=True))
leader.connect(calibrate=False)
try:
    while True:
        t0 = time.time()
        a = leader.get_action()
        print(json.dumps({"t": t0, **{k[:-4]: round(float(v), 2) for k, v in a.items()}}), flush=True)
        time.sleep(max(0.0, 1.0 / rate - (time.time() - t0)))
finally:
    leader.disconnect()
