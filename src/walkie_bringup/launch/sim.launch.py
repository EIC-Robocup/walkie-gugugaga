#!/usr/bin/env python3
"""Launch Walkie4 in MuJoCo with ros2_control, twist_mux, RViz2, and Foxglove bridge.

All nodes use simulated time (/clock) published by mujoco_ros2_control.
Closing the MuJoCo viewer window cleanly shuts down the entire launch.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _create_mujoco_node(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory("walkie_bringup")
    pkg_description = get_package_share_directory("walkie_description")

    controllers_yaml = os.path.join(
        pkg_description, "config", "ros2_controller", "mujoco_controllers.yaml"
    )
    plugins_yaml = os.path.join(pkg_bringup, "config", "mujoco_plugins.yaml")

    enable_sensors = LaunchConfiguration("enable_sensors").perform(context).lower() in (
        "true",
        "1",
        "yes",
    )

    params = [{"use_sim_time": True}, controllers_yaml]
    if enable_sensors:
        params.append(plugins_yaml)

    return [
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            output="screen",
            emulate_tty=True,
            parameters=params,
            remappings=[("/imu_sensor_broadcaster/imu", "/imu")],
            on_exit=Shutdown(),
        )
    ]


def generate_launch_description():
    pkg_bringup = get_package_share_directory("walkie_bringup")
    pkg_description = get_package_share_directory("walkie_description")

    robot_xacro = os.path.join(pkg_description, "robots", "gz_walkie.urdf.xacro")
    controllers_yaml = os.path.join(
        pkg_description, "config", "ros2_controller", "mujoco_controllers.yaml"
    )
    twist_mux_yaml = os.path.join(pkg_bringup, "config", "twist_mux.yml")
    default_rviz_config = os.path.join(pkg_bringup, "config", "rviz", "workshop.rviz")
    default_mujoco_model = os.path.join(pkg_description, "mujoco", "scene.xml")

    mujoco_model = LaunchConfiguration("mujoco_model")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")
    use_foxglove = LaunchConfiguration("use_foxglove")
    rviz_config = LaunchConfiguration("rviz_config")

    declare_args = [
        DeclareLaunchArgument(
            "mujoco_model",
            default_value=default_mujoco_model,
            description="Path to the MJCF scene file (must include walkie.xml and a plane geom named floor)",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run MuJoCo without the interactive GLFW viewer window",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz2 with the workshop layout",
        ),
        DeclareLaunchArgument(
            "use_foxglove",
            default_value="true",
            description="Start foxglove_bridge WebSocket server on port 8765",
        ),
        DeclareLaunchArgument(
            "enable_sensors",
            default_value="false",
            description="Enable simulated cameras and lidars in mujoco_ros2_control (higher CPU/GPU usage)",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=default_rviz_config,
            description="Path to RViz2 configuration file",
        ),
    ]

    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            robot_xacro,
            " ros2_control:=mujoco",
            " mujoco_model:=",
            mujoco_model,
            " mujoco_headless:=",
            headless,
        ]
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(robot_description_content, value_type=str),
                "use_sim_time": True,
            }
        ],
    )

    mujoco_ros2_control = OpaqueFunction(function=_create_mujoco_node)

    base_controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_broad",
            "omni_wheel_drive_controller",
            "imu_sensor_broadcaster",
            "--param-file",
            controllers_yaml,
        ],
    )

    upper_body_controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "lift_controller",
            "head_servo_controller",
            "left_joint_trajectory_controller",
            "right_joint_trajectory_controller",
            "left_gripper_controller",
            "right_gripper_controller",
            "--param-file",
            controllers_yaml,
        ],
    )

    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        output="screen",
        parameters=[twist_mux_yaml, {"use_sim_time": True}],
        remappings=[("/cmd_vel_out", "/omni_wheel_drive_controller/cmd_vel")],
    )

    foxglove_bridge = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "port": 8765,
                "address": "0.0.0.0",
                "send_buffer_limit": 50000000,
                "asset_uri_allowlist": [
                    r"^package://[\w./-]+\.(?:dae|fbx|glb|gltf|jpeg|jpg|mtl|obj|png|stl|tif|tiff|urdf|webp|xacro)$"
                ],
            }
        ],
        condition=IfCondition(use_foxglove),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        declare_args
        + [
            robot_state_publisher,
            mujoco_ros2_control,
            base_controllers_spawner,
            upper_body_controllers_spawner,
            twist_mux,
            foxglove_bridge,
            rviz,
        ]
    )
