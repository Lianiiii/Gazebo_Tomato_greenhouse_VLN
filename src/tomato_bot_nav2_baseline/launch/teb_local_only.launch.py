# 中文说明：无地图 TEB 最小局部栈 bringup。
# 组合：odom→TF 兜底 + points 高度过滤降采样 + depth→scan(可选) + controller_server(TEB)。
# local_costmap 观测源为 /teb/filtered_points（见 config/teb_local_only.yaml），
# 不再把原始 /camera/points 或 /scan 直接喂给 costmap。
# lifecycle_manager 默认不在此启动：由 run_teb_local.sh 等到 TF 就绪后再拉起，
# 避免 local_costmap activate 时 odom 帧尚不存在。
# 可选：enable_homotopy:=true 打开 TEB 同伦类规划（直线参考穿障时更易绕开）。
# 不启 map_server / AMCL / planner / bt_navigator。
# 前置：仿真已启动；已安装 teb_local_planner；不要同时开 NavDP/键盘。
# ROS 接口：
#   订阅 /camera/points、/odom
#   发布 /teb/filtered_points
#   可选发布 /scan（对照可视化）
#   发布 /cmd_vel、TF odom→base_link（兜底）
#   Action：follow_path (nav2_msgs/action/FollowPath) —— activate 后才有

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bool_arg(context, name: str) -> bool:
    return str(context.launch_configurations.get(name, 'false')).lower() in (
        '1', 'true', 'yes', 'on',
    )


def _launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('tomato_bot_nav2_baseline')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    start_lifecycle = LaunchConfiguration('start_lifecycle_manager')
    enable_homotopy = _bool_arg(context, 'enable_homotopy')

    controller_overrides = {
        'use_sim_time': use_sim_time,
        'FollowPath.enable_homotopy_class_planning': enable_homotopy,
    }
    # 打开同伦时略降 via-point 拉力，避免被直线参考钉死穿障
    if enable_homotopy:
        controller_overrides['FollowPath.weight_viapoint'] = 0.2

    return [
        LogInfo(msg=[
            'Bringup TEB local-only nodes; enable_homotopy=',
            'true' if enable_homotopy else 'false',
            ' (controller not activated yet unless start_lifecycle_manager:=true)',
        ]),
        Node(
            package='tomato_bot_nav2_baseline',
            executable='odom_to_tf',
            name='teb_odom_to_tf',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        # 高度过滤 + 整幅均匀降采样：去掉地面；勿前缀截断，否则 short_metal 会丢
        Node(
            package='tomato_bot_nav2_baseline',
            executable='points_height_filter',
            name='teb_points_height_filter',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': '/camera/points',
                'output_topic': '/teb/filtered_points',
                'height_frame': 'odom',
                # 地面实测≈0.10；metal 碰撞盒世界高度 0.136~0.356
                # （world 里的 -0.34 是模型 pose.z，不是实体高度，别拿它当阈值）
                'min_height': 0.12,
                'max_height': 1.20,
                'min_range': 0.35,
                'max_range': 4.5,
                'stride': 6,
                'max_points': 2500,
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'depth_to_scan.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, controller_overrides],
            remappings=[('cmd_vel', '/cmd_vel')],
        ),
        Node(
            condition=IfCondition(start_lifecycle),
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_teb_local',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['controller_server'],
                'bond_timeout': 60.0,
            }],
        ),
    ]


def generate_launch_description():
    pkg = get_package_share_directory('tomato_bot_nav2_baseline')
    default_params = os.path.join(pkg, 'config', 'teb_local_only.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use Gazebo /sim time'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='TEB local-only params yaml'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Autostart when lifecycle_manager is launched'),
        DeclareLaunchArgument(
            'start_lifecycle_manager', default_value='false',
            description='If true, start lifecycle_manager here; '
                        'run_teb_local.sh 默认 false，等 TF 后再启'),
        DeclareLaunchArgument(
            'enable_homotopy', default_value='false',
            description='If true, enable TEB homotopy class planning '
                        '(better detours when straight reference crosses obstacles)'),
        OpaqueFunction(function=_launch_setup),
    ])
