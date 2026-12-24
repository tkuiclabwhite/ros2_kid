"""完整系統 + RL（做法 A）：取代 usb_cam/camera.launch.py 來用，兩支不要同時開（序列埠會被搶）。

    ros2 launch rl_driver rl_policy.launch.py

和 camera.launch.py 的差別：
  1. 馬達 driver 換成 rl_driver_node（全身版，介面同 motor_control 的 driver_node，另外多 /rl/*）
     節點名稱一樣叫 dynamixel_driver（網頁 NodeMonitor 認這個名字）；參數讀 config/rl_driver.yaml 的 rl_driver: 段
  2. 多開 rl_policy（參數讀 rl_driver.yaml 的 rl_policy: 段）
  3. IMU（motionpackage switch）pub_hz 20 → 50
  4. 不開 walking_node、walking_web_bridge（12/10）：走路交給 RL，避免 walking 送腿 / 腰（ID 9）的指令；
     網頁 WalkingInterface 的 Generate、walking 參數因此不能用
相機、motion、網頁（rosbridge 9090、http_server、web_video_server）、影像處理都跟 camera.launch.py 一樣。

腿平常是 lab 模式（網頁 / motion 照常控制）；送 /rl/enable true 之後腿交給 RL，
這時 /joint_commands 裡腿的指令會被忽略，手、腰、頭照常。網頁按扭力（碰到腿）= 人接手，腿交回 lab、rl_policy 回 IDLE。
"""
import os
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction
from launch_ros.actions import Node

# 相機設定沿用 usb_cam 的 camera_config.py（裝在 usb_cam 的 share/launch 裡）
try:
    sys.path.append(os.path.join(get_package_share_directory('usb_cam'), 'launch'))
    from camera_config import CameraConfig, USB_CAM_DIR
    CAMERAS = [CameraConfig(name='camera1', param_path=Path(USB_CAM_DIR, 'config', 'params_1.yaml'))]
except Exception as e:  # noqa: BLE001
    print(f"Warning: camera_config 載入失敗（{e}），不開相機。")
    CAMERAS = []


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rl_driver'), 'config', 'rl_driver.yaml')
    with open(cfg) as f:
        drv_params = yaml.safe_load(f)['rl_driver']['ros__parameters']

    # 1) 相機（同 camera.launch.py）
    camera_nodes = [
        Node(
            package='usb_cam',
            executable='usb_cam_node',
            output='screen',
            name=camera.name,
            namespace=(camera.namespace or ''),
            parameters=[
                str(camera.param_path),
                {'save_dir': '/home/iclab/ros2_kid/src/usb_cam/config'},
            ],
            remappings=(camera.remappings or []),
        )
        for camera in CAMERAS
    ]

    # 2) 馬達 + RL
    driver_node = Node(
        package='rl_driver',
        executable='rl_driver_node',
        name='dynamixel_driver',
        output='screen',
        parameters=[drv_params],
    )
    rl_policy_node = Node(
        package='rl_driver',
        executable='rl_policy',
        name='rl_policy',
        output='screen',
        parameters=[cfg],
    )

    # 3) motion + IMU（IMU 改 50 Hz）；walking_node、walking_web_bridge 不開
    motion_node = Node(package='motionpackage', executable='motionpackage', name='motion_strategy', output='screen',
                       parameters=[{'location': 'ar'}])
    sensor_node = Node(
        package='motionpackage',
        executable='switch',
        name='unified_sensor_node',
        output='screen',
        parameters=[{'port': '/dev/ttyACM0'}, {'baud': 115200}, {'pub_hz': 100.0}],
    )

    # 4) 影像處理 + 網頁（同 camera.launch.py）
    image_node = Node(package='imageprocess', executable='image', name='image_node', output='screen')
    web_video = Node(package='web_video_server', executable='web_video_server', name='web_video_server')
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        parameters=[{'port': 9090, 'address': '0.0.0.0'}],
        output='screen',
    )
    http_server = ExecuteProcess(
        cmd=['python3', '/home/iclab/ros2_kid/hurocup_interface/http_server.py'],
        cwd='/home/iclab/ros2_kid/hurocup_interface',
        output='screen',
    )

    actions = (
        camera_nodes
        + [driver_node, rl_policy_node, motion_node, sensor_node]
        + [image_node, web_video, rosbridge_node, http_server]
    )
    return LaunchDescription([GroupAction(actions=actions)])
