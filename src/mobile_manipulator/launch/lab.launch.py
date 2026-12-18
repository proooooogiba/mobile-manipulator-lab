from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    share = Path(get_package_share_directory("mobile_manipulator"))
    urdf = xacro.process_file(str(share / "urdf/robot.urdf.xacro")).toxml()
    sim = {"use_sim_time": True}
    gz = ["gz", "sim", "-r", "-v", "3"]
    if not IfCondition(LaunchConfiguration("gui")).evaluate(context):
        gz.append("-s")
    gz.append(str(share / "worlds/lab.sdf"))

    topics = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
        "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
    ]
    for joint in ("waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "tool_roll"):
        topics.append(f"/arm/{joint}/cmd@std_msgs/msg/Float64]gz.msgs.Double")

    return [
        ExecuteProcess(cmd=gz, output="screen", on_exit=Shutdown(reason="Gazebo stopped")),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                sim,
                {
                    "robot_description": ParameterValue(urdf, value_type=str),
                    "publish_frequency": 50.0,
                },
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=topics,
            parameters=[sim],
            output="screen",
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-topic", "/robot_description", "-name", "wildthumper", "-z", "0.003"],
            parameters=[sim],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "config/lab.rviz")],
            parameters=[sim],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            OpaqueFunction(function=start),
        ]
    )
