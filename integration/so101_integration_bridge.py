import omni
import omni.timeline
import omni.kit.app
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
from isaacsim.core.utils.types import ArticulationAction

ARM_PATH = "/so101_new_calib"
CUBE_PATH = "/World/Cube"

JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper"
]

HOME = np.radians([0.0, -40.0, 30.0, 70.0, 0.0, 5.0])

if not rclpy.ok():
    rclpy.init()


class SO101Bridge(Node):

    def __init__(self):
        super().__init__("so101_integration_bridge")

        self.joint_pub = self.create_publisher(
            JointState, "/so101/joint_states", 10
        )

        self.cube_pub = self.create_publisher(
            PoseStamped, "/so101/sim/cube_pose", 10
        )

        self.cmd_sub = self.create_subscription(
            JointState, "/so101/joint_command", self.on_cmd, 10
        )

        self.timeline = omni.timeline.get_timeline_interface()
        self.arm = None
        self.cube = None
        self.target = {}
        self.ready = False

        self.subscription = (
            omni.kit.app.get_app()
            .get_update_event_stream()
            .create_subscription_to_pop(self.on_update)
        )

        print("SO101 Bridge Ready!")

    def on_cmd(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in JOINTS and np.isfinite(pos):
                self.target[name] = float(pos)

    def on_update(self, event):

        if not self.timeline.is_playing():
            self.ready = False
            self.target.clear()
            return

        try:
            if not self.ready:
                self.arm = SingleArticulation(
                    prim_path=ARM_PATH
                )
                self.arm.initialize()

                self.cube = SingleRigidPrim(
                    prim_path=CUBE_PATH
                )
                self.cube.initialize()

                self.indices = [
                    self.arm.get_dof_index(name)
                    for name in JOINTS
                ]

                kps = np.zeros(self.arm.num_dof)
                kds = np.zeros(self.arm.num_dof)
                eff = np.zeros(self.arm.num_dof)

                for name in JOINTS:
                    idx = self.arm.get_dof_index(name)

                    if name == "gripper":
                        kps[idx] = 8.0
                        kds[idx] = 0.4
                        eff[idx] = 2.0
                    else:
                        kps[idx] = 150.0
                        kds[idx] = 6.0
                        eff[idx] = 10.0

                ctrl = self.arm.get_articulation_controller()
                ctrl.set_gains(kps, kds)
                ctrl.set_max_efforts(eff)

                home = np.zeros(self.arm.num_dof)
                home[self.indices] = HOME

                self.arm.set_joint_positions(home)
                self.arm.set_joint_velocities(
                    np.zeros(self.arm.num_dof)
                )

                self.arm.apply_action(
                    ArticulationAction(joint_positions=home)
                )

                self.ready = True
                print("SO101 Initialized with HOME and gains!")

            rclpy.spin_once(self, timeout_sec=0.0)

            if self.target:
                indices = []
                positions = []

                for name, pos in self.target.items():
                    indices.append(self.arm.get_dof_index(name))
                    positions.append(pos)

                self.arm.apply_action(
                    ArticulationAction(
                        joint_positions=np.array(positions),
                        joint_indices=np.array(indices)
                    )
                )

            positions = self.arm.get_joint_positions()
            velocities = self.arm.get_joint_velocities()

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = JOINTS

            msg.position = [
                float(positions[i]) for i in self.indices
            ]

            msg.velocity = [
                float(velocities[i]) for i in self.indices
            ]

            self.joint_pub.publish(msg)

            pos, quat = self.cube.get_world_pose()

            pose = PoseStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = "world"

            pose.pose.position.x = float(pos[0])
            pose.pose.position.y = float(pos[1])
            pose.pose.position.z = float(pos[2])

            pose.pose.orientation.w = float(quat[0])
            pose.pose.orientation.x = float(quat[1])
            pose.pose.orientation.y = float(quat[2])
            pose.pose.orientation.z = float(quat[3])

            self.cube_pub.publish(pose)

        except Exception as e:
            print("SO101 Bridge Error:", e)
            self.ready = False


bridge = SO101Bridge()
