# Copyright 2026 TanLoc
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch the standalone, disabled-by-default QR detector."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Return the local camera QR detector without starting robot control."""
    arguments = [
        DeclareLaunchArgument(
            "enabled",
            default_value="false",
            choices=["true", "false"],
            description="Enable camera decoding at detector startup",
        ),
        DeclareLaunchArgument(
            "image_topic",
            default_value="/camera/image_raw",
            description="Local sensor_msgs/Image topic",
        ),
        DeclareLaunchArgument(
            "max_processing_fps",
            default_value="5.0",
            description="Maximum image decoding rate",
        ),
        DeclareLaunchArgument(
            "confirmation_frames",
            default_value="3",
            description="Consecutive fresh frames required for an event",
        ),
        DeclareLaunchArgument(
            "absence_seconds",
            default_value="1.0",
            description="Fresh-frame absence period before repeat detection",
        ),
    ]
    detector = Node(
        package="my_amr",
        executable="amr_qr_detector.py",
        name="amr_qr_detector",
        output="screen",
        parameters=[
            {
                "enabled": LaunchConfiguration("enabled"),
                "image_topic": LaunchConfiguration("image_topic"),
                "max_processing_fps": LaunchConfiguration(
                    "max_processing_fps"
                ),
                "confirmation_frames": LaunchConfiguration(
                    "confirmation_frames"
                ),
                "absence_seconds": LaunchConfiguration("absence_seconds"),
            }
        ],
    )
    return LaunchDescription(arguments + [detector])
