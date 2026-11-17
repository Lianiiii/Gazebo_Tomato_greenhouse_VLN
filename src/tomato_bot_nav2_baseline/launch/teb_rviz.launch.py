# 中文说明：单独启动 TEB 调试 RViz（局部代价地图 /scan /参考路径）。
# 用法：
#   终端A: ./run_tomato_bot_test.sh --scene single
#   终端B: ./run_teb_local.sh --goal_x ... --goal_y ...
#   终端C: ros2 launch tomato_bot_nav2_baseline teb_rviz.launch.py
# 不修改仿真 / NavDP；仅可视化。
# Fixed Frame: odom

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('tomato_bot_nav2_baseline')
    default_rviz = os.path.join(pkg, 'config', 'teb_local.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config = LaunchConfiguration('rviz_config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use Gazebo /clock'),
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz,
            description='RViz config for TEB local costmap debug'),
        Node(
            package='rviz2',
            executable='rviz2',
            name='teb_local_rviz',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
