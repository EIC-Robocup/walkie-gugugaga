#!/usr/bin/env python3
"""Launch foxglove_bridge standalone on ws://0.0.0.0:8765 for Foxglove Desktop / web."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration("port")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription(
        [
            DeclareLaunchArgument("port", default_value="8765", description="WebSocket port"),
            DeclareLaunchArgument("use_sim_time", default_value="true", description="Use /clock"),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "port": port,
                        "address": "0.0.0.0",
                        "send_buffer_limit": 50000000,
                        "asset_uri_allowlist": [
                            r"^package://[\w./-]+\.(?:dae|fbx|glb|gltf|jpeg|jpg|mtl|obj|png|stl|tif|tiff|urdf|webp|xacro)$"
                        ],
                    }
                ],
            ),
        ]
    )
