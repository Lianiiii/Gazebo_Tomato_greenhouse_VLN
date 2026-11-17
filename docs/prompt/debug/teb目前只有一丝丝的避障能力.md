# TEB似乎并没有构建好

## 上下文
- 上一次debug看/home/ylubt2204/tomato_ws/docs/prompt/debug/teb目前丝毫没有避障能力.md
- 现在情况：ros2 launch tomato_bot_nav2_baseline teb_rviz.launch.py能打开rviz查看点云与costmap情况;./run_teb_local.sh --goal_x 2.86 --goal_y 5.8也能运行。
- 问题1：我观察到rviz中红色点云只有相机那一层高度的点云，想知道这个高度是你设置的吗？并且TEB所用的costmap是以你设定的这一层高度的点云映射过来的吗？并且我想知道rviz中地面上的灰色表示的是costmap中有障碍的意思吗？
- 问题2：我观察到teb让bot有了一丝丝想绕行迹象，但是依旧只绕行了一点点，初步怀疑是因为地面脚下的metal障碍物它并没有检测到用来避障，因为问题一中设置的高度的问题。

## 需求
- 具体情况需要你自行诊断。如果确实是深度转costmap的高度没设置对，我需要高度能涵盖到地面，因为我就是要看它这方面的避障能力。如果是别的原因，也需要你自行诊断并修复。
- 我会在后台把仿真打开，并把车停到metal前面，--goal_x 2.86 --goal_y 5.8便是需要绕开metal并且到达metal对面的point。你可以自行运行。