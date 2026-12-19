from math import isfinite
import os
import xml.etree.ElementTree as ET
import yaml

from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import ExecuteProcess

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
    AppendEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, "r") as f:
        return yaml.safe_load(f)


def apply_link_mass_and_com(robot, link_config):
    links = {link.attrib["name"]: link for link in robot.findall("link")}

    for name, settings in link_config.items():
        if name not in links:
            raise ValueError(f"Unknown link in link_inertials.yaml: {name}")

        mass = float(settings["mass"])
        com = [float(coordinate) for coordinate in settings["com_xyz"]]
        if not isfinite(mass) or mass <= 0:
            raise ValueError(f"{name}: mass must be finite and positive")
        if len(com) != 3 or not all(map(isfinite, com)):
            raise ValueError(f"{name}: com_xyz must contain three finite coordinates")

        links[name].find("inertial/mass").set("value", str(mass))
        links[name].find("inertial/origin").set("xyz", " ".join(map(str, com)))


def apply_joint_dynamics(robot, effort_limits, friction_config):
    joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}

    for name, value in effort_limits.items():
        joint = joints.get(name)
        limit = joint.find("limit") if joint is not None else None
        if limit is None:
            raise ValueError(f"joint_effort_limits.yaml: {name} has no joint limit")
        effort = float(value)
        if not isfinite(effort) or effort < 0:
            raise ValueError(f"{name}: effort must be finite and non-negative")
        limit.set("effort", str(effort))

    for name, settings in friction_config.items():
        joint = joints.get(name)
        if joint is None or joint.attrib["type"] == "fixed":
            raise ValueError(f"joint_friction.yaml: {name} is not a movable joint")
        dynamics = joint.find("dynamics")
        if dynamics is None:
            dynamics = ET.SubElement(joint, "dynamics")
        for parameter, value in settings.items():
            if parameter not in {"friction", "damping"}:
                raise ValueError(f"joint_friction.yaml: unknown parameter {name}.{parameter}")
            coefficient = float(value)
            if not isfinite(coefficient) or coefficient < 0:
                raise ValueError(f"{name}: {parameter} must be finite and non-negative")
            dynamics.set(parameter, str(coefficient))


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("new_arm", package_name="new_arm_moveit_config")
        .robot_description(file_path="config/new_arm.urdf.xacro")
        .robot_description_semantic(file_path="config/new_arm.srdf")
        .robot_description_kinematics("config/kinematics.yaml")
        .to_moveit_configs()
    )

    robot = ET.fromstring(moveit_config.robot_description["robot_description"])
    link_config = load_yaml("new_arm_moveit_config", "config/link_inertials.yaml")
    effort_limits = load_yaml("new_arm_moveit_config", "config/joint_effort_limits.yaml")
    friction_config = load_yaml("new_arm_moveit_config", "config/joint_friction.yaml")
    apply_link_mass_and_com(robot, link_config)
    apply_joint_dynamics(robot, effort_limits, friction_config)
    moveit_config.robot_description["robot_description"] = ET.tostring(robot, encoding="unicode")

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

    aosagi_arm_description = get_package_share_directory("new_arm_description")
    pkg_ros_gz_sim = FindPackageShare(package='ros_gz_sim').find('ros_gz_sim')

    #gazeboのワールドファイル名
    world_file = 'empty.sdf'
    #gazebo上でのロボット名
    robot_name = 'aosagi_arm'

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    aosagi_arm_meshes_path = os.path.join(aosagi_arm_description,
    "meshes")

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(aosagi_arm_description)
    )

    set_env_vars_ros_package = AppendEnvironmentVariable(
        'ROS_PACKAGE_PATH',
        aosagi_arm_description
    )

    # ros_gz_simのgz_sim.launch.pyを使ってGazeboを起動
    # gz_args: -r=起動時に自動実行、-v 4=verbosityレベル4（デバッグ情報多め）
    start_gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [' -r -v 4 ', world_file]}.items()
    )

    # clock bridge: GazeboのシミュレーションクロックをROSの/clockトピックに流す
    # これによりROSノードがシミュレーション時間を使えるようになる
    # 書式: /トピック名@ROSメッセージ型[Gazeboメッセージ型
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # Gazebo上にロボットをspawnするノード
    # -topic robot_description: robot_state_publisherが配信するURDFトピックを読んでspawn
    # -name: Gazebo上でのエンティティ名
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', robot_name,
        ],
        output='screen'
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
            {"use_sim_time": use_sim_time},
        ],
    )


    # robot_state_publisher を普通の Node で
    
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": use_sim_time},
        ],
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
            # 指令の時刻と Servo のタイムアウト判定に同じ時計を使う
            ComposableNode(
                package="moveit_servo",
                plugin="moveit_servo::JoyToServoPub",
                name="joy_to_servo_node",
                parameters=[{"use_sim_time": use_sim_time}],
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
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    # Gazebo + ros2_control + MoveIt2 は起動順序に依存関係がある
    # 適切な順序で起動しないとコントローラのロードに失敗するため、
    # RegisterEventHandlerで「前のプロセスが終了/起動したら次を実行」と制御する

    # spawn_entity 終了後 → 2秒待って joint_state_broadcaster をロード
    # （spawnが完了してからでないとコントローラを紐づけられない）
    load_jsb_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[
                TimerAction(
                    period=2.0,  # Gazebo内部の初期化を待つため少し余裕を持たせる
                    actions=[joint_state_broadcaster_spawner ],
                )
            ],
        )
    )

    # joint_state_broadcaster ロード終了後 → arm_controller をロード
    load_arm_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner ,
            on_exit=[new_arm_controller_spawner],
        )
    )


    # arm_controller 起動後 → 2秒待って RViz を起動
    start_rviz_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=new_arm_controller_spawner,
            on_exit=[
                TimerAction(
                    period=2.0,
                    actions=[rviz_node],
                )
            ],
        )
    )

    #move_group
    run_move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        [
            robot_state_publisher,
            ros2_control_node,
            servo_node,
            servo_container,

            set_env_vars_resources,
            set_env_vars_ros_package,

            clock_bridge,
            start_gazebo_cmd,
            spawn_entity,

            load_jsb_event,
            load_arm_event,
            start_rviz_event,

            run_move_group,

        ]
    )

