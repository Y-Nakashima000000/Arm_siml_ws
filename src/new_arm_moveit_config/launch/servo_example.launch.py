import os
import yaml

from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import ExecuteProcess

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("new_arm", package_name="new_arm_moveit_config")
        .robot_description(file_path="config/new_arm.urdf.xacro")
        .robot_description_semantic(file_path="config/new_arm.srdf")
        .robot_description_kinematics("config/kinematics.yaml")
        .to_moveit_configs()
    )

    servo_params = load_yaml("new_arm_moveit_config", "config/servo.yaml")

    # RViz
    rviz_config_file = os.path.join(
        get_package_share_directory("new_arm_moveit_config"),
        "config",
        "aosagi.moveit.rviz",
    )

    rviz_stylesheet = os.path.join(
        get_package_share_directory("new_arm_moveit_config"),
        "rviz",
        "dark.qss",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file,
                    "--stylesheet", rviz_stylesheet],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )

    # Static TF (world -> base_link) : これ一本に統一
    static_tf = ExecuteProcess(
        cmd=[
            "ros2", "run", "tf2_ros", "static_transform_publisher",
            "0", "0", "0",
            "0", "0", "0",
            "world", "base_link",
        ],
        output="screen",
    )

    # robot_state_publisher を普通の Node で
    
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description],
    )
    
    
    # ros2_control
    ros2_controllers_path = os.path.join(
        get_package_share_directory("new_arm_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
    )

    new_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["new_arm", "-c", "/controller_manager"],
    )

    servo_container = ComposableNodeContainer(
        name="servo_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        composable_node_descriptions=[
            # Servo node
            ComposableNode(
                package="joy",
                plugin="joy::GameController",
                name="game_controller_node",
            ),
            # Joy → Servo
            ComposableNode(
                package="moveit_servo",
                plugin="moveit_servo::JoyToServoPub",
                name="joy_to_servo_node",
            ),
        ],
    )

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_node",
        parameters=[
            servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            static_tf,
            robot_state_publisher,
            ros2_control_node,
            joint_state_broadcaster_spawner,
            new_arm_controller_spawner,
            servo_node,
            rviz_node,
            servo_container
        ]
    )

