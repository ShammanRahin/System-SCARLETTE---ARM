import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from arm_v2_ros.kin import Arm


def generate_launch_description():
    home = os.path.expanduser("~")
    limits = os.path.join(home, "arm_ros", "arm_limits.yaml")
    mesh_dir = os.path.join(home, "arm_ros", "meshes")
    arm = Arm(limits)
    scale = float(os.environ.get("ARM_MESH_SCALE", "0.001"))
    urdf = arm.urdf(mesh_dir, scale, ghost=False)
    urdf_real = arm.urdf(mesh_dir, scale, ghost=True)
    rviz = os.path.join(get_package_share_directory("arm_v2_ros"), "config", "arm.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("agent", default_value="true", description="start the micro-ROS agent (UDP 8888)"),
        ExecuteProcess(cmd=["ros2", "run", "micro_ros_agent", "micro_ros_agent", "udp4", "--port", "8888"],
                       condition=IfCondition(LaunchConfiguration("agent")), output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="rsp_sim",
             parameters=[{"robot_description": urdf}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", name="rsp_real",
             parameters=[{"robot_description": urdf_real, "frame_prefix": "real/"}],
             remappings=[("joint_states", "/real/joint_states"), ("robot_description", "/real/robot_description")]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "base_link", "--child-frame-id", "real/base_link"]),
        Node(package="arm_v2_ros", executable="real_bridge", output="screen"),
        Node(package="arm_v2_ros", executable="claw_ik", output="screen",
             parameters=[{"limits_file": limits}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz], output="screen"),
    ])
