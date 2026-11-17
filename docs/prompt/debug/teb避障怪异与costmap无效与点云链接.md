# teb构建有问题debug

## 上下文 
- 上一次debug看/home/ylubt2204/tomato_ws/docs/prompt/debug/teb目前只有一丝丝的避障能力.md
- 上一次debug完状态：首先，我将bot起点设置在左一metal前方，（2.86，5.8）是左一metal后方的位置，启动./run_teb_local.sh --goal_x 2.86 --goal_y 5.8后，试图让bot绕过metal。我观察到：1.左一metal和右一metal之间居然有红色点云，但是实则两者之间是宽阔的走道。我初步怀疑将地面也视作障碍物了？具体情况需要你排查。2.绿色的filteredpoints与摄像头在一个水平高度。3.teb没有很好的绕过costmap很黑的地方，两点连线只有轻微的弯曲。

## 需求
- 首先需要你回答我teb用的costmap是由绿色的filteredpoints得到的吗？如果是的，我需要它更低一些，能识别到metal（metal的zpose为-0.34）最好。
- 我需要你解决左右两个metal之间还有点云的问题，具体原因是不是地面误识别你可以自行推断。
- 我会在后台把仿真打开，并把车停到metal前面，--goal_x 2.86 --goal_y 5.8便是需要绕开metal并且到达metal对面的point。你可以自行运行，测试

---

## 排查结论（2026-11-17）

### 需求1：TEB 的 costmap 是不是来自绿色 filteredpoints？→ 是

链路：`/camera/points` → `points_height_filter` → **`/teb/filtered_points`** → `VoxelLayer`（见 `config/teb_local_only.yaml` 的 `observation_sources: points`）。
绿色的就是这条。原始 `/camera/points` 和 `/scan` 都不再喂 costmap。

关于"metal 的 zpose 为 -0.34"：**这个 -0.34 是 world 文件里模型的 `pose.z`，不是 metal 实体的高度**。
metal 模型自己的碰撞盒是 `size 3.1 × 0.55 × 0.22`，`collision pose.z = 0.585894`，
所以 metal 在世界系里实际占 **z ≈ 0.136 ~ 0.356**。
若把 `min_height` 设成 -0.20，等于允许地面（实测 odom z ≈ 0.10）和一大片低处点全部通过，反而会糊满 costmap。
**正确做法是过滤残留地面、保留 0.12 以上的点**，这样 metal 和花盆/土槽都能被识别。

### 需求2：左右 metal 之间有红色点云 → 是地面 + RViz 显示误判

两件事叠加造成：

1. **RViz 里红色 `DepthPointsRaw`（`/camera/points`）默认是开着的**，它包含全部地面点，
   看起来就像"走道中间有障碍"。已改为默认关闭（`config/teb_local.rviz`）。
2. 实测走道区域（x 3.2–3.5, y 5.3–6.3）原始点数几千个，**z 全部是 0.10–0.11，即地面高度**。
   过滤节点 `min_height=0.12` 已把它们全部滤掉：过滤后该区域 **0 个点**，且过滤后点云 odom z 最小为 **0.183**。

所以"走道有点云"是地面点被误当障碍的视觉错觉，不是 metal 之间真有东西。

### 需求3：TEB 不绕行 → 三个真正的原因（都已修复）

**原因A：点云降采样用了前缀截断，把 metal 点整块丢掉了**（`points_height_filter.py`）
有序深度点云按行优先，旧代码一边扫一边在 `max_points` 处截断，
留下的是图像上方（高处）的点，脚下近地的 metal 全部被丢。
实测：前缀截断时保留点 z 的 p10/p50/p90 = 0.746/0.893/1.149，**metal 点 0 个**；
改为"扫完整幅 → 过滤 → 均匀降采样"后为 0.232/0.422/0.894，**metal 点 1375 个**。
→ 这是"TEB 只有一丝丝避障能力"的直接原因：它根本看不到近处金属。

**原因B：local_costmap 只有 4×4 m，目标落在滚动窗口外**
目标 (2.86, 5.80) 在窗口右边界 x=1.20 之外，TEB 直接 `not feasible`。
→ 改为 8×8 m。

**原因C：客户端每 0.2 s 重发一次 FollowPath，把 TEB 的轨迹无限打断**（`teb_local_client.py`）
`refresh_period=2.0` 到点重发 → 旧 goal 被 Nav2 立刻 abort（状态6）→
`_goal_handle` 被清空 → tick 认为"没在跑"立刻重发 → 再 abort……
实测形成 **102 次 abort / 23 s（约 5 Hz）**，TEB 每次拿到的新路径都被下一次打断，
内部优化根本收敛不出一条绕行轨迹。
→ 改为：两次下发之间强制间隔 `refresh_period`（与是否有在跑 goal 无关）。
修复后同样路线仅 **6 次 abort、0 次 not feasible**，15 s 到达。

### 验证结果（真实轨迹）

从 (−1.50, 5.80) 出发，目标 (2.86, 5.80)，录制 `/odom` 共 1033 个点：

- 终点 (2.55, 5.61)，距目标 0.24 m，在 `arrive_dist=0.3` 内
- 全程 **0 次进入任何 metal 碰撞盒**（含 0.2 m 机器人半径余量）
- x ∈ [−0.6, 0.6] 时 y 从 5.80 降到 **4.07–4.37**，即从 metal 南侧绕行
- 距 metal c0 最近 **0.334 m**，距 c2 最近 **1.139 m**

### 关于 homotopy

按需求已做成**启动时可选项**，默认关：
`./run_teb_local.sh --goal_x 2.86 --goal_y 5.8 --enable_homotopy`
打开时会同时把 `weight_viapoint` 降到 0.2，避免被直线参考路径钉死。

### 改动文件

- `src/tomato_bot_nav2_baseline/tomato_bot_nav2_baseline/points_height_filter.py`
  （全幅过滤 + 均匀降采样；`min_height` 默认 0.12）
- `src/tomato_bot_nav2_baseline/tomato_bot_nav2_baseline/teb_local_client.py`
  （修复 abort/重发风暴）
- `src/tomato_bot_nav2_baseline/config/teb_local_only.yaml`（costmap 4→8 m）
- `src/tomato_bot_nav2_baseline/launch/teb_local_only.launch.py`（OpaqueFunction + `enable_homotopy` 参数）
- `src/tomato_bot_nav2_baseline/config/teb_local.rviz`（关闭红色原始点云）
- `run_teb_local.sh`（`--enable_homotopy` / `--disable_homotopy`）
- `src/tomato_bot_nav2_baseline/README.md`
