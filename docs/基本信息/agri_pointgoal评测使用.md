# Agri PointGoal 测试集使用说明

> 更新日期：2026-10-28  
> 资产：`assets/agri_scenes/single_tomato/{easy,middle,high}/`  
> 评测：`eval_pointgoal_wheeled.py`（CLI 对齐 NavDP `eval_pointgoal_wheeled.py`）

## 资产

| 路径 | N | 说明 |
|------|---|------|
| `assets/agri_scenes/single_tomato/easy/` | 24 | 过道直行 / 短距 |
| `assets/agri_scenes/single_tomato/middle/` | 6 | 跨垄 / 中长距 |
| `assets/agri_scenes/single_tomato/high/` | 3 | 更难通道（当前样本少） |

每个目录含：

- `pointgoal_start_goal_pairs.npy`：`(N,5) = [sx,sy,gx,gy,yaw]`，与 N1 相同
- `scene.yaml` / `meta.json`

坐标来源：`docs/基本信息/单个番茄-难度等级-起点目标位置.xlsx`

## 跑评测

```bash
cd /home/ylubt2204/tomato_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# 终端1：单大棚仿真
./run_tomato_bot_test.sh --scene single

# 终端2：NavDP server（按你现有方式，默认 port 8888）

# 终端3：一键评测（四种模式都可切换）
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy --safe_mode critic
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/middle --safe_mode fused
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/high --safe_mode clearance --num_episodes 3

# 关闭本次评测的 NavDP server 回放视频（server 默认仍开启；需 server 已支持 save_fps_video）
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy --no_server_video
```

也可用类别目录 + index（子目录字典序：`easy=0, high=1, middle=2`）：

```bash
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato --scene_index 0
```

### 测评模式 `--safe_mode`

| 模式 | 含义 |
|------|------|
| `raw` | 原始 NavDP（默认）：直接用 server 返回的 top-1 轨迹 |
| `critic` | 仅用 NavDP critic value 做候选排序 |
| `clearance` | 仅用客户端 depth BEV 轮迹净空做硬拒绝/排序 |
| `fused` | critic + clearance 融合（C1 推荐） |

切换方式：在 `./run_eval_pointgoal.sh` 后加 `--safe_mode <模式>` 即可，无需改代码。  
结果目录会按模式分开，互不覆盖。

### 常用参数（与 N1 对齐的部分）

| 参数 | 默认 | 含义 |
|------|------|------|
| `--scene_dir` | `./assets/agri_scenes/single_tomato` | 类别或难度目录 |
| `--scene_index` | `0` | 类别目录下子目录下标 |
| `--num_episodes` | `-1` | `-1`=跑完该 npy |
| `--port` | `8888` | NavDP server |
| `--speed` | `0.5` | MPC 速度 |
| `--arrive_dist` | `1.0` | 成功阈值（论文 SR） |
| `--safe_mode` | `raw` | `raw` / `critic` / `clearance` / `fused` |
| `--max_steps` | `2000` | 单集约 10Hz 上限 |
| `--episode_start` | `0` | 从第 k 条开始 |
| `--pose_stuck_dist` | `0.05` | 世界位姿卡住位移阈值(m) |
| `--pose_stuck_time` | `8.0` | 世界位姿卡住持续时间(s) |
| `--near_obstacle_dist` | `0.35` | 前方贴障判定距离(m) |
| `--no_server_video` | off | 评测请求关闭 server 自动回放 mp4 |
| `--rear_turn_enable` | on | 身后/大偏角目标先原地转再调 NavDP |

## 输出

`results/agri_pointgoal/<algo>_<safe_mode>/single_tomato/<difficulty>/metric.csv`

例如：`results/agri_pointgoal/navdp_fused/single_tomato/easy/metric.csv`

列：`episode,success,spl,distance,traj_length,final_dist,status,...`

`status` 常见取值：

| status | 含义 |
|--------|------|
| `success` | 到达 `arrive_dist` 内 |
| `collision` | 世界位姿卡住且前方 depth 贴障 |
| `stuck` | 世界位姿卡住但未判贴障 |
| `timeout` | 跑满 `max_steps` |
| `plan_timeout` | 连续无有效规划 |
| `error:*` | 单集异常（如 HTTP 断开） |

说明：NavDP server 的 `*_fps_pointgoal.mp4` 只是相机图 + 轨迹叠加，**不能单独证明 bot 是否执行了轨迹**；执行是否正常看仿真本体运动与 `traj_length`。

## 复位说明

每集调用 `/gazebo/set_entity_state` 把 `tomato_bot` 瞬移到起点。  
diff-drive 的 `/odom` 不会因此清零，因此 runner 把「世界系相对 goal」补偿成当前 odom 系 goal，再交给与手测客户端相同的规划链路。  
无论 success / collision / stuck / timeout，本集结束后都会进入下一集复位。
