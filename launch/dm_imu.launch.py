import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port", default_value="", description="IMU 串口路径 (留空自动检测)"
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/livox/imu",
                description="IMU 数据发布话题",
            ),
            DeclareLaunchArgument(
                "frame_id", default_value="body", description="IMU 坐标系 ID"
            ),
            DeclareLaunchArgument(
                "hz", default_value="0", description="发布频率限制 (0=原始数据率)"
            ),
            Node(
                package="dm_imu",
                executable="dm_imu_node",
                name="dm_imu_node",
                parameters=[
                    {
                        "port": LaunchConfiguration("port"),
                        "imu_topic": LaunchConfiguration("imu_topic"),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "hz": LaunchConfiguration("hz"),
                    }
                ],
                output="screen",
            ),
        ]
    )
