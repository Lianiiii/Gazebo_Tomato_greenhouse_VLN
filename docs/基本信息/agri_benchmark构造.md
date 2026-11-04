# Agri_benchmark 构造说明（场景切换 MVP）

> 更新日期：2026-10-23  
> 需求来源：[`docs/prompt/准备完成agri_benchmark.md`](../prompt/准备完成agri_benchmark.md)  
> 设计参考：`/home/ylubt2204/agri_navdp/NavDP/docs/论文/Agri_benchmark.md`  
> N1 评测参考：`/home/ylubt2204/agri_navdp/NavDP/eval_pointgoal_wheeled.py`

---

## 1. 本次做了什么 / 没做什么

### 已完成

1. **玉米田资产接入（Classic，不改 Gazebo 版本）**
   - 现有 tomato 栈继续用 **Gazebo Classic**
   - 在 `src/virtual_maize_field` 用 git worktree 挂载上游 **`ros2`（Classic）** 分支
   - **不改动** `popcorn_field/virtual_maize_field`（仍停在 `ros2-gz`，仅作备份/对照）
   - `popcorn_field/COLCON_IGNORE`：避免 colcon 扫到两份同名包
2. **场景一键切换**
   - `./run_tomato_bot_test.sh --scene single|dual|maize`
   - `maize` 自动使用 `~/.ros/virtual_maize_field/generated.world`
   - 缺失 world 时自动生成可复现配置 `agri_nav_mini_seed42`（seed=42）
3. **最小 launch 手术（位姿透传）**
   - spawn 支持 `yaw`
   - world launch 可传 `x/y/z/yaw`，大棚默认位姿不变
4. **Agri_benchmark 协议骨架**
   - `assets/agri_scenes/`（协议骨架）
5. **本文档**
6. **（后续已补）`single_tomato/{easy,middle,high}` npy + `eval_pointgoal_wheeled.py`**

### 明确未做 / 已过时项

- ~~固化 `pointgoal_start_goal_pairs.npy`~~ → 单大棚 `single_tomato` 已从 xlsx 固化
- ~~多 episode 自动 runner~~ → 见仓库根 `eval_pointgoal_wheeled.py` / `./run_eval_pointgoal.sh`
- ~~运行时 Gazebo `SetEntityState` 复位~~ → runner 内已实现（+ odom 补偿）
- 双棚跨棚 episode 采样
- 改 NavDP 客户端话题 / 迁 gz-sim / IsaacSim
- **玉米田主线已放弃**（资产可留档，后续实验不用）

---

## 2. 为什么这样接玉米田？

| 选项 | 结论 |
|------|------|
| 直接用 `popcorn_field` 当前 `ros2-gz` | ❌ 依赖 gz-sim，和 TomatoBot Classic 插件不兼容 |
| 把 TomatoBot 迁到新 Gazebo | ❌ 违反「不改 Gazebo 版本 / 改动最少」 |
| worktree 挂 Classic `ros2`，只当 world 资产 | ✅ **采用** |

主路径始终是：

```text
run_tomato_bot_test.sh
  → tomato_farm_world.launch.py   (Gazebo Classic)
  → spawn_tomato_bot.launch.py    (TomatoBot)
  → /cmd_vel /odom /camera...
  → run_navdp_pointgoal_client.sh （可选）
```

玉米田只替换 `world:=...`，并追加 model/media 路径；**不**走 maize 自带 `simulation.launch.py` 作为主启动。

---

## 3. 目录与关键路径

| 用途 | 路径 |
|------|------|
| Classic 玉米田包（worktree） | `src/virtual_maize_field` |
| 原始 gz 克隆（保留不动） | `popcorn_field/virtual_maize_field`（`ros2-gz`） |
| colcon 忽略 popcorn | `popcorn_field/COLCON_IGNORE` |
| 生成 world 缓存 | `~/.ros/virtual_maize_field/generated.world` |
| 生成 spawn 参考 | `~/.ros/virtual_maize_field/robot_spawner.launch.py` |
| 可复现 config | `src/virtual_maize_field/config/agri_nav_mini_seed42.yaml` |
| 协议骨架 | `assets/agri_scenes/` |
| 一键启动 | `run_tomato_bot_test.sh` |

许可注意：`virtual_maize_field` 为 **GPLv3**，作为外置资产使用；不要假设可与本仓库其它包合并重新许可。

---

## 4. 你怎么用（日常命令）

### 4.1 环境（每个新终端）

```bash
cd /home/ylubt2204/tomato_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

### 4.2 切场景启动

```bash
# 单大棚（默认，回归用）
./run_tomato_bot_test.sh --scene single

# 双大棚
./run_tomato_bot_test.sh --scene dual

# 玉米田（Classic generated.world + TomatoBot）
./run_tomato_bot_test.sh --scene maize
```

键盘控制请**另开终端**前台运行：

```bash
source /opt/ros/humble/setup.bash
source /home/ylubt2204/tomato_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run tomato_bot_controller keyboard_control
```

### 4.3 PointGoal 客户端（场景已起、NavDP server 已开）

```bash
./run_navdp_pointgoal_client.sh --goal_x <x> --goal_y <y>
```

说明：
- 客户端接口**不随场景改变**（仍是 `/cmd_vel` `/odom` 相机话题）
- **goal 坐标必须落在当前场景世界系**；大棚的 goal 不能直接拿到玉米田用
- 玉米田可参考 `~/.ros/virtual_maize_field/gt_map.csv`、`markers.csv`、`gt_map.png`

### 4.4 重新生成玉米田（可复现）

```bash
ros2 run virtual_maize_field generate_world agri_nav_mini_seed42
```

注意：官方 `generate_world` 在**传入 config 文件时会忽略 CLI `--seed`**。  
本仓库因此提供了内含 `seed: 42` 的 `agri_nav_mini_seed42.yaml`。

---

## 5. 首次接入 / 重建包（若换机器）

```bash
cd /home/ylubt2204/tomato_ws

# 1) Classic worktree（若尚未存在）
cd popcorn_field/virtual_maize_field
git fetch origin ros2
git worktree add /home/ylubt2204/tomato_ws/src/virtual_maize_field origin/ros2
# 建议：cd src/virtual_maize_field && git switch -c ros2 --track origin/ros2

# 2) 避免重复包名
touch /home/ylubt2204/tomato_ws/popcorn_field/COLCON_IGNORE

# 3) 依赖（示例）
sudo apt-get install -y python3-shapely python3-jinja2 python3-opencv \
  python3-matplotlib python3-yaml python3-packaging python3-rospkg

# 4) 编译（本机 setuptools 对 --symlink-install/--uninstall 不友好，用普通 install）
cd /home/ylubt2204/tomato_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select virtual_maize_field tomato_bot_description tomato_farm_simulator
source install/setup.bash

# 5) 生成 world
ros2 run virtual_maize_field generate_world agri_nav_mini_seed42
```

---

## 6. 接口契约（保证导航不因换场景坏掉）

| 接口 | 类型 | 谁提供 |
|------|------|--------|
| `/cmd_vel` | `geometry_msgs/Twist` | 客户端发，Gazebo diff-drive 收 |
| `/odom` | `nav_msgs/Odometry` | TomatoBot 插件 |
| RGB / Depth / CameraInfo | sensor_msgs | TomatoBot 相机插件 |
| spawn 实体名 | `tomato_bot` | `spawn_entity.py` |

场景切换**只改 world 几何与 spawn 位姿**，不改机器人 URDF/插件/话题名。

玉米田启动时额外导出：

- 先 `source /usr/share/gazebo/setup.sh`（保留系统 shader/media）
- `GAZEBO_MODEL_PATH` += `.../virtual_maize_field/models` 与 `.../Media/models`
- `GAZEBO_RESOURCE_PATH` **追加** media 路径（不可覆盖系统路径，否则 rtshaderlib 丢失会导致 gzserver 崩溃）

spawn 策略：

- **解析** `robot_spawner.launch.py` 里的 x/y/z/yaw
- **不执行** maize 自带 spawner（避免双 spawn、缺少 robot_state_publisher）

---

## 7. Agri_benchmark 协议（与 N1 对齐的部分）

### 7.1 目录

见 `assets/agri_scenes/`：

```text
assets/agri_scenes/
├── single_tomato/{easy,middle,high}/   # 主测试集（已含 npy）
├── agri_greenhouse_single/shed_0/     # 旧骨架
├── agri_greenhouse_dual/dual_0/
└── agri_maize_nav/maize_0/            # 已放弃主线，仅留档
```

旧骨架（`agri_greenhouse_*` / `agri_maize_nav`）仍是：`scene.yaml` + `meta.json`。  
**已补齐**：`single_tomato/{easy,middle,high}/pointgoal_start_goal_pairs.npy`（来源 xlsx）。  
一键评测：仓库根目录 `eval_pointgoal_wheeled.py` / `./run_eval_pointgoal.sh`。

### 7.2 npy 列定义

```python
# (N, 5) float64
# [start_x, start_y, goal_x, goal_y, init_yaw]
```

与 N1 `eval_pointgoal_wheeled.py` / `pointnav_reset` 一致。

### 7.3 建议指标（下一轮统一）

| 指标 | 建议 |
|------|------|
| Success | 终点距离 &lt; **1.0 m**（先统一；N1 脚本侧曾用 1.5，env done 1.0） |
| SPL | `clip(直线距离 / 轨迹长, 0, 1) * success` |
| Timeout / Stuck / Collision | 按固定 max_steps 与速度窗判定 |

当前 tomato 客户端默认 `arrive_dist=0.3`，**只适合手测**，不适合直接当论文 SR。

### 7.4 与 N1 评测脚本的差距

| 能力 | N1 `eval_pointgoal_wheeled.py` | 本仓库现状 |
|------|--------------------------------|------------|
| 场景资产 | USD | Gazebo `.world`（`scene.yaml` 指向） |
| episode | 自动读 `*pointgoal*.npy` | `single_tomato/{easy,middle,high}` 已固化 |
| reset | `pointnav_reset` 设 pose+yaw | `SetEntityState` + odom 补偿 |
| goal | 每 episode 更新 | runner 每集更新（补偿到 odom 系） |
| 指标 CSV | success/spl/distance | `results/agri_pointgoal/.../metric.csv` |

---

## 8. 当前用法（单大棚测试集）

```bash
./run_tomato_bot_test.sh --scene single
# NavDP server @ :8888
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/middle --safe_mode fused
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/high --num_episodes 3
```

对照列：`NavDP-raw`（`--safe_mode raw`）vs C1（`--safe_mode fused`）。

后续可补：双棚跨棚 episode；扩充 high/middle 样本量。

---

## 9. 验收清单

```bash
# A. 大棚回归
./run_tomato_bot_test.sh --scene single
# 期望：与原来一致，出现 /cmd_vel

# B. 玉米田
./run_tomato_bot_test.sh --scene maize
# 期望：Classic 加载 generated.world，TomatoBot 在田头附近
#       /cmd_vel /odom /camera 可用

# C. 包与可复现 world
ros2 pkg prefix virtual_maize_field
head -3 ~/.ros/virtual_maize_field/generated.world   # 应含 Seed: 42
```

---

## 10. 本次改动文件一览

| 路径 | 说明 |
|------|------|
| `src/virtual_maize_field/` | Classic worktree + `config/agri_nav_mini_seed42.yaml` |
| `popcorn_field/COLCON_IGNORE` | 忽略 gz 树，避免重名包 |
| `src/tomato_bot_description/launch/spawn_tomato_bot.launch.py` | 增加 yaw |
| `src/aoc_tomato_farm/tomato_farm_simulator/launch/tomato_farm_world.launch.py` | 透传 x/y/z/yaw |
| `run_tomato_bot_test.sh` | `--scene maize` |
| `assets/agri_scenes/**` | 协议骨架 |
| `docs/基本信息/agri_benchmark构造.md` | 本文档 |
