"""Part B-1 ROS 2 side (start the Isaac Sim scene first: bash isaac/run_sim.sh).

ros2 launch so101_b1 b1_sim.launch.py                      # mux + waypoint pick-and-place
ros2 launch so101_b1 b1_sim.launch.py teleop:=true          # + leader arm (backend:=sine without hardware)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("teleop", default_value="false"),
        DeclareLaunchArgument("backend", default_value="lerobot"),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("leader_id", default_value="my_leader"),
        DeclareLaunchArgument("initial_mode", default_value="waypoint"),
        # Isaac Sim publishes /clock; timing (interpolation, ramps) follows sim time even if rendering slows the sim
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package="so101_b1", executable="cmd_mux", output="screen",
             parameters=[{"initial_mode": LC("initial_mode"), "use_sim_time": LC("use_sim_time")}]),
        Node(package="so101_b1", executable="waypoint_pnp", output="screen",
             parameters=[{"use_sim_time": LC("use_sim_time")}]),
        Node(package="so101_b1", executable="leader_teleop", output="screen", condition=IfCondition(LC("teleop")),
             parameters=[{"backend": LC("backend"), "port": LC("port"), "leader_id": LC("leader_id"),
                          "use_sim_time": LC("use_sim_time")}]),
    ])
