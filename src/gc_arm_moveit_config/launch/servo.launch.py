"""MoveIt(ros2_control + move_group + RViz) + MoveIt Servo(실시간 조그).

  ros2 launch gc_arm_moveit_config servo.launch.py mock_all:=true
  # 다른 터미널에서 조그 입력
  ros2 run gc_arm_teleop keyboard_jog
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def launch_setup(context):
    desc_share = get_package_share_directory("gc_arm_description")
    moveit_share = get_package_share_directory("gc_arm_moveit_config")

    joints_config = LaunchConfiguration("joints_config").perform(context) or os.path.join(
        desc_share, "config", "joints.yaml")
    mock_all = LaunchConfiguration("mock_all").perform(context)
    can_interface = LaunchConfiguration("can_interface").perform(context)

    moveit_config = (
        MoveItConfigsBuilder("gc_arm", package_name="gc_arm_moveit_config")
        .robot_description(
            file_path=os.path.join(desc_share, "urdf", "gc_arm.urdf.xacro"),
            mappings={"joints_config": joints_config, "mock_all": mock_all, "can_interface": can_interface},
        )
        .robot_description_semantic(file_path="config/gc_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        # 지정하지 않으면 기본 파이프라인(ompl+pilz+chomp...)을 찾다가 pilz_cartesian_limits.yaml 없음으로 실패
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    with open(os.path.join(moveit_share, "config", "servo.yaml")) as f:
        servo_params = {"moveit_servo": yaml.safe_load(f)}

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_share, "launch", "moveit.launch.py")),
        launch_arguments={
            "joints_config": joints_config,
            "mock_all": mock_all,
            "can_interface": can_interface,
            "rviz": LaunchConfiguration("rviz").perform(context),
        }.items(),
    )

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=[
            servo_params,
            {"update_period": 0.01},
            {"planning_group_name": "arm"},
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )
    return [moveit, servo_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("joints_config", default_value=""),
        DeclareLaunchArgument("mock_all", default_value="false"),
        DeclareLaunchArgument("can_interface", default_value="auto"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=launch_setup),
    ])
