#!/usr/bin/env bash
# 中文说明：单轮 pointgoal 闭环验证。干净重启 Gazebo（odom 归零）+ 跑客户端，
# 输出成功/失败、耗时与关键事件计数。用法：tools/run_pointgoal_trial.sh <tag> [goal_x] [goal_y]
set -u

TAG="${1:-trial}"
GOAL_X="${2:-2.1536}"
GOAL_Y="${3:-5.9117}"
WS=/home/ylubt2204/tomato_ws
WORLD="$WS/install/tomato_farm_simulator/share/tomato_farm_simulator/worlds/short_metal_4pack/tomato_farm_short_metal_4pack_gazebo_classic.world"
LOG=/tmp/trial_${TAG}.log
SIMLOG=/tmp/trial_${TAG}_sim.log
MAX_SEC=420

# 1) 干净重启仿真（odom 必须从零开始，瞬移不重置轮速积分）
pkill -9 gzserver 2>/dev/null
pkill -9 gzclient 2>/dev/null
pkill -9 -f tomato_farm_world.launch.py 2>/dev/null
pkill -9 -f keyboard_control 2>/dev/null
sleep 2

set -u
# ROS 的 setup.bash 会读写未定义变量，source 期间必须临时关掉 nounset
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
if [ -f /usr/share/gazebo/setup.sh ]; then source /usr/share/gazebo/setup.sh; fi
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GAZEBO_MODEL_PATH="$WS/install/tomato_farm_simulator/share/tomato_farm_simulator/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="/opt/ros/humble/lib:${GAZEBO_PLUGIN_PATH:-}"

nohup ros2 launch tomato_farm_simulator tomato_farm_world.launch.py \
  "world:=$WORLD" x:=-1.319580 y:=6.130444 z:=0.159948 yaw:=-0.038137 \
  headless:=True > "$SIMLOG" 2>&1 < /dev/null &

# 2) 等机器人 spawn
for _ in $(seq 1 90); do
  if grep -q "Successfully spawned entity \[tomato_bot\]" "$SIMLOG" 2>/dev/null; then break; fi
  sleep 2
done
if ! grep -q "Successfully spawned entity \[tomato_bot\]" "$SIMLOG" 2>/dev/null; then
  echo "RESULT tag=$TAG FAIL: spawn timeout"; exit 1
fi
sleep 3

# 3) 跑客户端（conda navdp 环境由 run_navdp_pointgoal_client.sh 负责激活）
cd "$WS" || exit 1
START=$(date +%s)
timeout "$MAX_SEC" ./run_navdp_pointgoal_client.sh \
  --goal_x "$GOAL_X" --goal_y "$GOAL_Y" --safe_mode fused \
  --navdp_root /home/ylubt2204/agri_navdp/NavDP --speed 0.4 \
  > "$LOG" 2>&1
RC=$?
END=$(date +%s)

# 4) 汇总
ARRIVED=0
grep -q "到达目标附近\|控制环判定到达" "$LOG" && ARRIVED=1
DIST=$(grep -oE "dist=[0-9.]+m" "$LOG" | tail -1)
ROT=$(grep -c "C1 fallback rotate" "$LOG")
SOFT=$(grep -c "C1 soft_accept" "$LOG")
FORCE=$(grep -c "C1 force_forward" "$LOG")
STALL=$(grep -c "位置停滞" "$LOG")
REV=$(grep -c "倒车脱困" "$LOG")
SERVO=$(grep -c "目标直服" "$LOG")
REAR=$(grep -c "rear_turn:" "$LOG")
# 实际到达耗时：从首条日志到“到达”那条的 ROS 时间戳差
ACT=$(python3 - "$LOG" <<'PY'
import re, sys
txt = re.sub(r'\x1b\[[0-9;]*m', '', open(sys.argv[1], encoding='utf-8', errors='ignore').read())
ev = []
for ln in txt.splitlines():
    m = re.search(r'\[(INFO|WARN)\]\s*\[([0-9.]+)\]', ln)
    if m:
        ev.append((float(m.group(2)), ln))
if not ev:
    print('?'); raise SystemExit
t0 = ev[0][0]
for t, ln in ev:
    if '到达目标附近' in ln or '控制环判定到达' in ln:
        print('%.0f' % (t - t0)); raise SystemExit
print('?')
PY
)

echo "RESULT tag=$TAG arrived=$ARRIVED rc=$RC wall=$((END-START))s reach=${ACT}s ${DIST:-dist=?}"
echo "       rotate=$ROT soft=$SOFT force=$FORCE stall=$STALL reverse=$REV servo=$SERVO rear=$REAR"
echo "       log=$LOG"
exit 0