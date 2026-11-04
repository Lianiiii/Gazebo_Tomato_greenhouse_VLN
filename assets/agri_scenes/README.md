# agri_scenes：Agri_benchmark 场景协议

对齐 InternVLA-N1 System-1 的目录习惯，适配本仓库 Gazebo Classic + TomatoBot。

## 层级

```text
assets/agri_scenes/
├── single_tomato/                 # 农业场景（单大棚番茄）
│   ├── easy/
│   │   ├── scene.yaml
│   │   ├── meta.json
│   │   └── pointgoal_start_goal_pairs.npy
│   ├── middle/
│   └── high/
├── agri_greenhouse_single/shed_0/ # 旧骨架（保留）
├── agri_greenhouse_dual/dual_0/
└── agri_maize_nav/maize_0/        # 已放弃玉米田主线，仅留档
```

与 N1 `assets/scenes/cluttered_easy/easy_0/` 的对应关系：

| N1 | Agri |
|----|------|
| `cluttered_easy`（类别） | `single_tomato`（场景） |
| `easy_0`（场景实例） | `easy` / `middle` / `high`（难度实例） |
| `*.usd` + `pointgoal_*.npy` | `scene.yaml`（指向 `.world`）+ `pointgoal_*.npy` |

## episode 列定义（与 N1 相同）

`pointgoal_start_goal_pairs.npy`：`float64`，形状 `(N, 5)`

| 列 | 含义 |
|----|------|
| 0 | start_x（世界系，米） |
| 1 | start_y |
| 2 | goal_x |
| 3 | goal_y |
| 4 | init_yaw（弧度） |

当前 `single_tomato` 规模（来自 `docs/基本信息/单个番茄-难度等级-起点目标位置.xlsx`）：

| 难度 | N |
|------|---|
| easy | 24 |
| middle | 6 |
| high | 3 |

## 一键评测

```bash
# 终端1：场景
./run_tomato_bot_test.sh --scene single

# 终端2：NavDP server（示例）
# conda activate navdp && 按你的习惯启动 server --port 8888

# 终端3：评测（CLI 对齐 NavDP/eval_pointgoal_wheeled.py）
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy
# 或按类别 + index（字典序：easy=0, high=1, middle=2）
./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato --scene_index 0
```

指标输出：`results/agri_pointgoal/<algo>/single_tomato/<difficulty>/metric.csv`

详见：`docs/基本信息/agri_benchmark构造.md`
