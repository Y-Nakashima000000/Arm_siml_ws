import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import xacro
from moveit_configs_utils import MoveItConfigsBuilder

def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return file.read()
    except EnvironmentError:  # parent of IOError, OSError *and* WindowsError where available
        return None


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:  # parent of IOError, OSError *and* WindowsError where available
        return None


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder("new_arm", package_name="new_arm_moveit_config")
        .robot_description(file_path="config/new_arm.urdf.xacro")
        .robot_description_semantic(file_path="config/new_arm.srdf")
        .robot_description_kinematics("config/kinematics.yaml")
        .to_moveit_configs()
    )

    # MoveGroupInterface demo executable
    move_group_demo = Node(
        name="new_arm_run_move_group",
        package="new_arm_run_move_group",
        executable="new_arm_run_move_group",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {
                "use_sim_time": True,
                "pose": ParameterValue(LaunchConfiguration("pose"), value_type=str),
                "manage_servo": ParameterValue(
                    LaunchConfiguration("manage_servo"), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "pose",
            default_value="none",
            description="Named target for new_arm. 'none' only registers the obstacle.",
        ),
        DeclareLaunchArgument(
            "manage_servo",
            default_value="true",
            description="Pause Servo during the planned motion and resume it afterward.",
        ),
        move_group_demo,
    ])
