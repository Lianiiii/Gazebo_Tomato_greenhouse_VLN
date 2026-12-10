#!/usr/bin/env bash
# ============================================================================
# run_teb_local.sh
# 中文说明：启动无地图 TEB 局部规划（points 过滤 + controller_server + 直线 FollowPath）。
# 前置：./run_tomato_bot_test.sh 已运行；已安装/编译 teb_local_planner；
#       不要开 NavDP 客户端或 keyboard_control（都抢 /cmd_vel）。
# 用法：
#   ./run_teb_local.sh --goal_x 4.0 --goal_y 1.5
#   ./run_teb_local.sh --goal_x 4.0 --goal_y 1.5 --arrive_dist 0.3
#   ./run_teb_local.sh --goal_x 2.86 --goal_y 5.8 --enable_homotopy
# ============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROS_DISTRO="humble"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
log_info()  { echo -e "${GREEN}[INFO]${NC}  $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

GOAL_X=""
GOAL_Y=""
ENABLE_HOMOTOPY="false"
EXTRA_CLIENT_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --goal_x) GOAL_X="${2:-}"; shift 2 ;;
    --goal_y) GOAL_Y="${2:-}"; shift 2 ;;
    --enable_homotopy|--homotopy)
      ENABLE_HOMOTOPY="true"; shift 1 ;;
    --disable_homotopy)
      ENABLE_HOMOTOPY="false"; shift 1 ;;
    --yaw|--arrive_dist|--path_step|--refresh_period|--controller_id|--goal_checker_id)
      EXTRA_CLIENT_ARGS+=("$1" "${2:-}"); shift 2 ;;
    -h|--help)
      echo "用法: $0 --goal_x <x> --goal_y <y> [--arrive_dist 0.3] [--enable_homotopy]"
      echo "目标坐标与 NavDP 相同：/odom 世界系。"
      echo "  --enable_homotopy  打开 TEB 同伦类规划（直线参考穿障时更易绕开；默认关）"
      exit 0 ;;
    *)
      log_error "未知参数: $1"
      exit 1 ;;
  esac
done

if [ -z "$GOAL_X" ] || [ -z "$GOAL_Y" ]; then
  log_error "必须提供 --goal_x 与 --goal_y（odom 系，同 NavDP）"
  exit 1
fi

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/install/setup.bash"
# DDS 必须和仿真侧完全一致，否则两边分属不同 DDS 域：
# TEB 收不到 /odom 和 /camera/points，client 收不到位姿，
# 表现为“打印完目标后静默卡住”。更糟的是 fastrtps 会抢占 UDP 7400，
# 让 cyclonedds 报 “Failed to find a free participant index for domain 0”。
# 因此以正在运行的 gzserver 为准，而不是硬写某种 RMW。
SIM_RMW=""
for _p in $(pgrep -f 'gzserver ' 2>/dev/null); do
  _v="$(tr '\0' '\n' < "/proc/$_p/environ" 2>/dev/null \
        | sed -n 's/^RMW_IMPLEMENTATION=//p' | head -1)"
  if [ -n "$_v" ]; then SIM_RMW="$_v"; break; fi
done
if [ -n "$SIM_RMW" ] && [ "${RMW_IMPLEMENTATION:-}" != "$SIM_RMW" ]; then
  log_info "对齐仿真侧 DDS：${RMW_IMPLEMENTATION:-unset} -> ${SIM_RMW}"
  export RMW_IMPLEMENTATION="$SIM_RMW"
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
# CycloneDDS 默认 MaxAutoParticipantIndex=10，仿真侧(Gazebo/RViz/RSP)
# 已占去大半；TEB 再起 6 个节点就会报
# “Failed to find a free participant index for domain 0”。
# 保留原 URI 的网卡设置(eth0)，只把上限抬到 32。
case "${RMW_IMPLEMENTATION}" in
  *cyclonedds*)
    if [ -n "${CYCLONEDDS_URI:-}" ]; then
      if ! printf '%s' "$CYCLONEDDS_URI" | grep -q MaxAutoParticipantIndex; then
        # Discovery 必须放在 <Domain> 内部（CYCLONEDDS 0.10 schema）
        export CYCLONEDDS_URI="${CYCLONEDDS_URI%</Domain></CycloneDDS>}<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"
      fi
    fi
    ;;
esac
# 注意：不要 unset CYCLONEDDS_URI —— cyclonedds 靠它选网卡(eth0)，
# 去掉后会退化到 lo（非多播），反而连不上。fastrtps 下该变量无影响。
log_info "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"

if ! ros2 pkg prefix teb_local_planner >/dev/null 2>&1; then
  log_error "未找到 teb_local_planner。"
  log_error "请先: ./install_baseline_deps.sh  或  ./rebuild_teb_only.sh"
  exit 1
fi

if ! ros2 pkg prefix tomato_bot_nav2_baseline >/dev/null 2>&1; then
  log_error "未找到 tomato_bot_nav2_baseline，请先 colcon build --packages-select tomato_bot_nav2_baseline"
  exit 1
fi

# 清掉上次中断留下的 TEB / depth→scan / lifecycle / client，避免抢节点名与 DDS 脏状态
log_info "清理可能残留的 TEB 相关进程..."
for pat in 'lifecycle_manager_teb_local' 'nav2_controller/controller_server' \
           'teb_odom_to_tf' 'depthimage_to_laserscan_node' 'camera_depth_frame_tf' \
           'teb_local_client' 'teb_points_height_filter' 'points_height_filter' \
           'tomato_bot_nav2_baseline teb_local'; do
  pids="$(pgrep -f "$pat" || true)"
  if [ -n "$pids" ]; then
    # shellcheck disable=SC2086
    kill -9 $pids 2>/dev/null || true
  fi
done
sleep 1

if pgrep -af 'keyboard_control' >/dev/null 2>&1; then
  log_error "检测到 keyboard_control 正在运行，会与 TEB 抢 /cmd_vel。"
  log_error "请先在键盘终端 Ctrl+C 退出，或: pkill -f keyboard_control"
  exit 1
fi
if pgrep -af 'navdp_.*_client' >/dev/null 2>&1; then
  log_error "检测到 NavDP 客户端正在运行，会与 TEB 抢 /cmd_vel。"
  exit 1
fi

log_info "检查仿真 /odom 是否在发布（最多约 30s，墙钟）..."
log_info "若尚未起仿真，请另开终端: ./run_tomato_bot_test.sh --scene single"

# Gazebo 有时启动后处于 pause，topic 有 Publisher 但不发数据。
# 注意：DDS/FastRTPS 异常时 ros2 service call 可能永久挂起，必须加 timeout。
if timeout 5 ros2 service list 2>/dev/null | grep -q '/unpause_physics'; then
  log_info "尝试 /unpause_physics（最多 5s，超时则跳过）..."
  if timeout 5 ros2 service call /unpause_physics std_srvs/srv/Empty {} >/dev/null 2>&1; then
    log_info "/unpause_physics 已调用"
  else
    log_warn "/unpause_physics 超时或失败；若 Gazebo 仍暂停，请在窗口点 Play ▶"
  fi
else
  log_warn "未检测到 /unpause_physics（或 service list 超时）；请确认 Gazebo 在 Play"
fi

PYBIN=/usr/bin/python3
if [ ! -x "$PYBIN" ]; then PYBIN=python3; fi
if "$PYBIN" - <<'PY'
import sys
import time
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy, qos_profile_sensor_data

def try_recv(qos, seconds):
    # 每次独立 init，避免多次 rclpy.init 冲突
    rclpy.init()
    node = rclpy.create_node('teb_odom_wait')
    got = {'ok': False}
    def cb(_msg):
        got['ok'] = True
    node.create_subscription(Odometry, '/odom', cb, qos)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and not got['ok']:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    return got['ok']

# tomato_bot_diff_drive: RELIABLE KEEP_LAST(1)
qos_rel = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)
ok = try_recv(qos_rel, 15.0) or try_recv(qos_profile_sensor_data, 10.0) or try_recv(10, 5.0)
sys.exit(0 if ok else 1)
PY
then
  log_info "/odom 正常"
else
  log_error "未收到 /odom（topic 可能有 Publisher，但无数据——常见于 Gazebo 暂停）。"
  log_error "请确认仿真未暂停；或运行: ros2 service call /unpause_physics std_srvs/srv/Empty {}"
  log_error "自检: ./tools/diag_teb_preflight --clean"
  exit 1
fi

cleanup() {
  if [ -n "${LIFECYCLE_PID:-}" ]; then
    kill "$LIFECYCLE_PID" 2>/dev/null || true
  fi
  if [ -n "${BRINGUP_PID:-}" ]; then
    kill "$BRINGUP_PID" 2>/dev/null || true
  fi
  for pat in 'lifecycle_manager_teb_local' 'nav2_controller/controller_server' \
             'teb_odom_to_tf' 'depthimage_to_laserscan_node' 'camera_depth_frame_tf'; do
    pids="$(pgrep -f "$pat" || true)"
    if [ -n "$pids" ]; then
      # shellcheck disable=SC2086
      kill -9 $pids 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT

log_info "启动 TEB 节点（暂不 activate，先等 TF）"
log_info "enable_homotopy=${ENABLE_HOMOTOPY}"
log_warn "请勿同时运行 NavDP 客户端或 keyboard_control"
ros2 launch tomato_bot_nav2_baseline teb_local_only.launch.py \
  use_sim_time:=true start_lifecycle_manager:=false \
  enable_homotopy:="${ENABLE_HOMOTOPY}" &
BRINGUP_PID=$!

log_info "等待 TF odom → base_link ..."
TF_OK=0
for i in $(seq 1 60); do
  # 用系统 python+tf2；use_sim_time 与仿真对齐
  if "$PYBIN" - <<'PY'
import sys
import rclpy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('teb_tf_wait')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
buf = Buffer(cache_time=Duration(seconds=10.0))
TransformListener(buf, node)
ok = False
for _ in range(20):
    rclpy.spin_once(node, timeout_sec=0.1)
    try:
        buf.lookup_transform('odom', 'base_link', rclpy.time.Time())
        ok = True
        break
    except Exception:
        pass
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
PY
  then
    TF_OK=1
    break
  fi
  sleep 1
done

if [ "$TF_OK" -ne 1 ]; then
  log_error "60s 内仍无 TF odom→base_link。"
  log_error "请检查: ros2 topic echo /odom --once"
  log_error "以及: ros2 run tf2_ros tf2_echo odom base_link"
  exit 1
fi
log_info "TF odom→base_link 已就绪，开始 activate controller_server"

ros2 launch tomato_bot_nav2_baseline teb_activate.launch.py use_sim_time:=true &
LIFECYCLE_PID=$!

log_info "等待 follow_path action 就绪..."
for _ in $(seq 1 90); do
  if ros2 action list 2>/dev/null | grep -q 'follow_path'; then
    log_info "检测到 follow_path"
    break
  fi
  sleep 1
done

if ! ros2 action list 2>/dev/null | grep -q 'follow_path'; then
  log_error "follow_path 未就绪，请检查 controller_server / teb 插件日志"
  log_error "常见原因：仿真未起、TF odom→base_link 缺失、参数类型错误"
  exit 1
fi

sleep 1
log_info "发送 odom 目标 ($GOAL_X, $GOAL_Y) ..."
ros2 run tomato_bot_nav2_baseline teb_local_client -- \
  --goal_x "$GOAL_X" --goal_y "$GOAL_Y" "${EXTRA_CLIENT_ARGS[@]}"

log_info "客户端结束；bringup 仍在运行。Ctrl+C 退出本脚本以关闭 bringup。"
wait "$BRINGUP_PID"
