"""上機檢查用（也可以單純當「只開硬體」用）：IMU（motionpackage switch，50 Hz）+ rl_driver_node（扭力預設關）。
檢查時用：另一個終端機跑 ros2 run rl_driver rl_check。
⚠️ 不要同時開原本的完整系統（motor_control driver、walking 等），序列埠會被搶。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("rl_driver"), "config", "rl_driver.yaml")
    return LaunchDescription([
        Node(package="motionpackage", executable="switch", name="unified_sensor_node", output="screen",
             parameters=[{"pub_hz": 50.0}]),
        Node(package="rl_driver", executable="rl_driver_node", name="rl_driver", output="screen", parameters=[cfg]),
    ])
