# 中文说明：将 TomatoBot RGB-D 深度图转为 /scan（LaserScan）。
# ROS 接口：
#   订阅 /camera/depth/image_raw、/camera/depth/camera_info
#   发布 /scan
# 不修改 URDF；仅外挂节点。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('tomato_bot_nav2_baseline')
    default_params = os.path.join(pkg, 'config', 'depth_to_scan.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use Gazebo /sim time'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='depthimage_to_laserscan params yaml'),
        # 注意：仅靠 yaml 时，本机曾出现仍使用包默认 output_frame=
        # "camera_depth_frame" 的情况；该 frame 不在 URDF 中，local_costmap
        # MessageFilter 会丢弃全部 /scan，TEB 因此完全不避障。
        # 这里用显式 parameters 强制覆盖为 camera_link。
        Node(
            package='depthimage_to_laserscan',
            executable='depthimage_to_laserscan_node',
            name='depthimage_to_laserscan',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'output_frame': 'camera_link',
                    'scan_time': 0.066,
                    'range_min': 0.30,
                    'range_max': 6.0,
                    'scan_height': 10,
                },
            ],
            # Humble 节点内部话题名为 depth / depth_camera_info；
            # 同时兼容少数版本的 image / camera_info 命名。
            remappings=[
                ('depth', '/camera/depth/image_raw'),
                ('depth_camera_info', '/camera/depth/camera_info'),
                ('image', '/camera/depth/image_raw'),
                ('camera_info', '/camera/depth/camera_info'),
                ('scan', '/scan'),
            ],
        ),
        # 兜底：若仍有节点误发 camera_depth_frame，提供与 camera_link 重合的 TF，
        # 避免 MessageFilter 因缺帧把障碍全部丢掉。
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_depth_frame_tf',
            output='screen',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_depth_frame',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
