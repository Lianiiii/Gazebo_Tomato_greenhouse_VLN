# tomato_bot_nav2_baseline

大棚场景下与 **NavDP 隔离** 的 **无地图 TEB** 局部规划 baseline。

| 项目 | 说明 |
|---|---|
| 论文方法 | TEB（Rösmann et al.） |
| 实现 | `teb_local_planner::TebLocalPlannerROS`（Nav2 Controller 插件） |
| 全局规划 | **无**（当前位置→目标的直线参考路径） |
| 定位 / 地图 | **无**（只用 `/odom` + rolling local costmap） |

**不修改** 场景、`tomato_bot_description`、NavDP server/client。

> 旧版「SLAM → AMCL → NavFn → TEB/DWA」全栈已废弃删除。

## 依赖

```bash
# Nav2 控制器 + 深度转激光 + TEB（apt 无则走源码）
./install_baseline_deps.sh
# 或仅重编 TEB：
./rebuild_teb_only.sh

cd ~/tomato_ws
colcon build --packages-select tomato_bot_nav2_baseline
source install/setup.bash
```

## 使用流程

```text
终端A: ./run_tomato_bot_test.sh --scene single

# 与 NavDP、键盘互斥（都抢 /cmd_vel）
终端B: ./run_teb_local.sh --goal_x 4.0 --goal_y 1.5

# 直线参考穿障、需要大幅绕开时，可打开同伦类规划：
# ./run_teb_local.sh --goal_x 2.86 --goal_y 5.8 --enable_homotopy

# 可选：单独开 RViz 看局部代价地图 /scan /参考路径
终端C: ros2 launch tomato_bot_nav2_baseline teb_rviz.launch.py
```

`--goal_x/--goal_y` 与 NavDP PointGoal 相同：**`/odom` 世界系**。  
`--enable_homotopy` 默认关闭；打开后会启用 TEB `enable_homotopy_class_planning`，并略降 `weight_viapoint`。

## 可视化（局部代价地图）

- 配置：`config/teb_local.rviz`（Fixed Frame=`odom`）
- 启动：`ros2 launch tomato_bot_nav2_baseline teb_rviz.launch.py`
- 重点看：
  - `LocalCostmap` → `/local_costmap/costmap`（有障碍时应有占用/膨胀；灰色/黑=占用，周围渐变=膨胀）
  - `FilteredPoints` → `/teb/filtered_points`（高度过滤+降采样后的点；默认看这个）
  - `DepthPointsRaw` → `/camera/points`（原始点云，默认关闭）
  - `ReferencePath` → `/teb_local/reference_path`（绿色直线）
  - `LocalPlan` → `/local_plan`（TEB 变形后的局部轨迹）
- 避障失效自检：`./tools/diag_teb_avoidance`

## ROS 接口摘要

- 局部障碍观测链路：`/camera/points` → `points_height_filter` → `/teb/filtered_points` → VoxelLayer
- 高度过滤（odom/Z）：过滤节点 `min_height≈0.12`、`max_height≈1.20`（地面实测约 0.10；short_metal 顶部约 0.14~0.36）
- 降采样：先按 stride 扫完整幅再均匀截到 `max_points`（禁止前缀截断，否则金属点会丢）
- VoxelGrid：`z_voxels≤16`（硬限制；超过会报错并卡住）
- 可选保留：`depth_to_scan` 仍可发布 `/scan`（仅可视化/对照，**不再**喂 costmap）
- 控制 / 里程计：`/cmd_vel`、`/odom`
- 坐标系：`odom` → `base_link`（无 `map`）
- Action：`follow_path`（`nav2_msgs/action/FollowPath`）
- 重发节奏：客户端两次下发 FollowPath 至少间隔 `refresh_period`（默认 2 s）。
  新 goal 会把旧 goal 立刻 abort，若一看到没在跑就重发，会形成 ~5 Hz 的
  abort/重发风暴，TEB 内部轨迹被反复打断，绕障收敛不出来。

## DDS 必须和仿真一致（否则静默卡死）

`run_teb_local.sh` 会自动读取正在运行的 `gzserver` 的 `RMW_IMPLEMENTATION` 并跟随，
不再硬写 FastRTPS。原因：

- 仿真在 CycloneDDS、TEB 在 FastRTPS 时，两者是**不同的 DDS 域**，
  TEB 收不到 `/odom` 与 `/camera/points`。客户端 `_pose` 恒为 None，
  tick 直接 return，表现为**打印完目标后静默卡住、再无任何日志**。
- FastRTPS 会占用 UDP **7400**，与 CycloneDDS domain 0 冲突，
  导致 CycloneDDS 报 `Failed to find a free participant index for domain 0`。
- CycloneDDS 默认 `MaxAutoParticipantIndex=10`，仿真侧已占大半，
  TEB 再起 6 个节点会超限。脚本会把该上限抬到 **32**
  （`Discovery` 必须写在 `<Domain>` 内部）。
- **不要 unset `CYCLONEDDS_URI`**：它负责选网卡（eth0），去掉后会退化到
  非多播的 `lo`，反而连不上。

自检：正常启动后 `points_height_filter` 日志里应持续出现
`filter ok: in=... out_msgs=...`；若一条都没有，就是 DDS 没对上。

- 调试话题：`/teb_local/reference_path`、`/local_costmap/costmap`、`/local_plan`
- RViz：默认只开绿色 `FilteredPoints`；红色 `DepthPointsRaw`（含地面）默认关闭，避免把走道地面误当成障碍点云
## 包内文件

- `launch/depth_to_scan.launch.py`：深度转激光
- `launch/teb_local_only.launch.py`：最小局部栈
- `launch/teb_rviz.launch.py`：代价地图 / TEB 调试可视化
- `config/teb_local_only.yaml`：TEB + local costmap
- `config/teb_local.rviz`：RViz 配置
- 节点：`ros2 run tomato_bot_nav2_baseline teb_local_client -- --goal_x ... --goal_y ...`
