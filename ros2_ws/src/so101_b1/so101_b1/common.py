"""Shared names for Part B-1 nodes."""
import os

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]

TOPIC_JOINT_STATES = "/so101/joint_states"     # sensor_msgs/JointState  (Isaac Sim -> ROS)
TOPIC_JOINT_COMMAND = "/so101/joint_command"   # sensor_msgs/JointState  (mux -> Isaac Sim)
TOPIC_CMD_WAYPOINT = "/so101/cmd/waypoint"     # sensor_msgs/JointState  (waypoint_pnp -> mux)
TOPIC_CMD_TELEOP = "/so101/cmd/teleop"         # sensor_msgs/JointState  (leader_teleop -> mux)
TOPIC_MODE = "/so101/mode"                     # std_msgs/String "waypoint" | "teleop" (latched)
SRV_SET_MODE = "/so101/set_mode"               # std_srvs/SetBool  true=teleop, false=waypoint
SRV_PICK_PLACE = "/so101/pick_place"           # std_srvs/Trigger  start one waypoint pick-and-place
TOPIC_LOAD_START = "/mission/load_start"       # std_msgs/Empty    mission manager -> arm: start loading
TOPIC_LOADED = "/mission/loaded"               # std_msgs/Bool     arm -> mission manager: True=done, False=aborted
TOPIC_PNP_STATE = "/so101/pnp_state"           # std_msgs/String  current waypoint name / IDLE (for logs)
TOPIC_CUBE_POSE = "/so101/sim/cube_pose"       # geometry_msgs/PoseStamped ground truth (evaluation only)
SRV_SIM_RESET = "/so101/sim/reset"             # std_srvs/Trigger


def default_config(name):
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("so101_b1"), "config", name)
    except Exception:
        return os.path.join(os.path.dirname(__file__), "..", "config", name)


def latched_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
