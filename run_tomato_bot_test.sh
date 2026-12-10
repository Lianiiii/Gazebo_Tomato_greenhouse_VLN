#!/usr/bin/env bash
# ============================================================================
# run_tomato_bot_test.sh
# 中文说明：一键启动场景 + TomatoBot + RViz（不重复 spawn）。
# 用法：./run_tomato_bot_test.sh [--scene single|dual|maize|complex_water|complex_clutter|complex_mixed]
#   single（默认）  = 扩展后的 short_metal_4pack
#   dual            = 双大棚 short_metal_4pack_dual
#   maize           = Classic 玉米田（virtual_maize_field 生成的 generated.world）
#   complex_water   = 单大棚 + 过道取水站 / 肥料堆 / 工具车
#   complex_clutter = 单大棚 + 工具车 / 肥料堆 / 花盆灌木杂物
#   complex_mixed   = 单大棚 + 全部道具，并替换部分番茄植株
# ============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROS_DISTRO="humble"
MAIZE_CACHE="${ROS_HOME:-$HOME/.ros}/virtual_maize_field"
MAIZE_WORLD="$MAIZE_CACHE/generated.world"
MAIZE_SPAWNER="$MAIZE_CACHE/robot_spawner.launch.py"
# 注意：generate_world 在传入 config 时会忽略 CLI --seed，故用带 seed 的预设
MAIZE_CONFIG="agri_nav_mini_seed42"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; BLUE='\033[0;34m'; NC='\033[0m'
log_info()  { echo -e "${GREEN}[INFO]${NC}  $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }
log_step()  { echo -e "${BLUE}[STEP]${NC}  $1"; }

cleanup() {
  log_step "正在关闭系统..."
  if [ -n "${KEYBOARD_PID:-}" ]; then kill "$KEYBOARD_PID" 2>/dev/null || true; fi
  if [ -n "${RVIZ_PID:-}" ]; then kill "$RVIZ_PID" 2>/dev/null || true; fi
  if [ -n "${GAZEBO_PID:-}" ]; then kill "$GAZEBO_PID" 2>/dev/null || true; fi
  pkill -f "tomato_farm_world.launch.py" 2>/dev/null || true
  pkill -9 gzserver 2>/dev/null || true
  pkill -9 gzclient 2>/dev/null || true
}
trap cleanup EXIT

source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$SCRIPT_DIR/install/setup.bash"
# 必须保留系统 gazebo media/shader 路径；后面只能追加，不能覆盖
if [ -f /usr/share/gazebo/setup.sh ]; then
  # shellcheck source=/dev/null
  source /usr/share/gazebo/setup.sh
elif [ -f /usr/share/gazebo-11/setup.sh ]; then
  # shellcheck source=/dev/null
  source /usr/share/gazebo-11/setup.sh
fi

# 清理残留 Gazebo，避免端口占用导致黑屏
pkill -9 gzserver 2>/dev/null || true
pkill -9 gzclient 2>/dev/null || true
sleep 1

# WSL 下 CycloneDDS 易耗尽 participant，固定 FastDDS 更稳
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export GAZEBO_MODEL_PATH="$SCRIPT_DIR/install/tomato_farm_simulator/share/tomato_farm_simulator/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="/opt/ros/$ROS_DISTRO/lib:${GAZEBO_PLUGIN_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"

SCENE="single"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --scene)
      SCENE="${2:-}"
      if [ -z "$SCENE" ]; then
        log_error "--scene 需要参数 single|dual|maize|complex_water|complex_clutter|complex_mixed"
        exit 1
      fi
      shift 2
      ;;
    --scene=*)
      SCENE="${1#*=}"
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [--scene single|dual|maize|complex_water|complex_clutter|complex_mixed]"
      echo "  --scene single           单大棚（默认，扩展后的 short_metal_4pack）"
      echo "  --scene dual             双大棚（short_metal_4pack_dual）"
      echo "  --scene maize            玉米田（virtual_maize_field Classic generated.world）"
      echo "  --scene complex_water    单大棚 + 取水站 / 肥料堆 / 工具车"
      echo "  --scene complex_clutter  单大棚 + 工具车 / 肥料堆 / 花盆灌木"
      echo "  --scene complex_mixed    单大棚 + 全部道具，并替换部分番茄植株"
      exit 0
      ;;
    *)
      log_error "未知参数: $1（期望 --scene single|dual|maize|complex_water|complex_clutter|complex_mixed）"
      exit 1
      ;;
  esac
done

SPAWN_X="-1.319580"
SPAWN_Y="6.130444"
SPAWN_Z="0.159948"
SPAWN_YAW="-0.038137"

parse_maize_spawn_pose() {
  # 只解析 maize 生成的 robot_spawner.launch.py 中的位姿，不执行该 spawner
  python3 - "$MAIZE_SPAWNER" <<'PY'
import re, sys
path = sys.argv[1]
text = open(path, encoding="utf-8").read()
vals = {}
for flag, key in (("-x", "x"), ("-y", "y"), ("-z", "z"), ("-Y", "yaw")):
    m = re.search(rf'"{re.escape(flag)}"\s*,\s*"([-\d.eE]+)"', text)
    if not m:
        raise SystemExit(f"cannot parse {key} from {path}")
    vals[key] = m.group(1)
print(vals["x"], vals["y"], vals["z"], vals["yaw"])
PY
}

ensure_maize_world() {
  local cfg_src="$SCRIPT_DIR/src/virtual_maize_field/config/${MAIZE_CONFIG}.yaml"
  local need_gen=0
  if [ ! -f "$MAIZE_WORLD" ] || [ ! -f "$MAIZE_SPAWNER" ]; then
    need_gen=1
  elif [ -f "$cfg_src" ] && [ "$cfg_src" -nt "$MAIZE_WORLD" ]; then
    log_warn "玉米田 config 比 generated.world 新，重新生成"
    need_gen=1
  fi
  if [ "$need_gen" -eq 0 ]; then
    return 0
  fi
  log_step "正在生成玉米田 world: $MAIZE_CONFIG"
  if ! ros2 pkg prefix virtual_maize_field >/dev/null 2>&1; then
    log_error "未找到包 virtual_maize_field。请先:"
    log_error "  cd $SCRIPT_DIR && colcon build --packages-select virtual_maize_field"
    exit 1
  fi
  ros2 run virtual_maize_field generate_world "$MAIZE_CONFIG"
  if [ ! -f "$MAIZE_WORLD" ]; then
    log_error "生成失败，未找到: $MAIZE_WORLD"
    exit 1
  fi
}

case "$SCENE" in
  single)
    WORLD_REL="worlds/short_metal_4pack/tomato_farm_short_metal_4pack_gazebo_classic.world"
    WORLD_FILE="$SCRIPT_DIR/install/tomato_farm_simulator/share/tomato_farm_simulator/$WORLD_REL"
    if [ ! -f "$WORLD_FILE" ]; then
      WORLD_FILE="$SCRIPT_DIR/src/aoc_tomato_farm/tomato_farm_simulator/$WORLD_REL"
    fi
    ;;
  dual)
    WORLD_REL="worlds/short_metal_4pack_dual/tomato_farm_short_metal_4pack_dual_gazebo_classic.world"
    WORLD_FILE="$SCRIPT_DIR/install/tomato_farm_simulator/share/tomato_farm_simulator/$WORLD_REL"
    if [ ! -f "$WORLD_FILE" ]; then
      WORLD_FILE="$SCRIPT_DIR/src/aoc_tomato_farm/tomato_farm_simulator/$WORLD_REL"
    fi
    ;;
  complex_water|complex_clutter|complex_mixed)
    # 复杂化场景：与 single 同一套大棚与出生位姿，仅 world 里追加道具
    WORLD_REL="worlds/$SCENE/tomato_farm_${SCENE}_gazebo_classic.world"
    WORLD_FILE="$SCRIPT_DIR/install/tomato_farm_simulator/share/tomato_farm_simulator/$WORLD_REL"
    if [ ! -f "$WORLD_FILE" ]; then
      WORLD_FILE="$SCRIPT_DIR/src/aoc_tomato_farm/tomato_farm_simulator/$WORLD_REL"
    fi
    ;;
  maize)
    ensure_maize_world
    WORLD_FILE="$MAIZE_WORLD"
    MAIZE_SHARE="$(ros2 pkg prefix virtual_maize_field)/share/virtual_maize_field"
    export GAZEBO_MODEL_PATH="$MAIZE_SHARE/models:$MAIZE_SHARE/Media/models:${GAZEBO_MODEL_PATH:-}"
    # heightmap 贴图使用 file://materials/...；追加到系统路径之后，避免冲掉 rtshaderlib
    export GAZEBO_RESOURCE_PATH="${GAZEBO_RESOURCE_PATH:+$GAZEBO_RESOURCE_PATH:}$MAIZE_SHARE/Media/models:$MAIZE_SHARE"
    read -r SPAWN_X SPAWN_Y SPAWN_Z SPAWN_YAW < <(parse_maize_spawn_pose)
    # heightmap 上略抬高再落下，避免轮子生成时陷入地形碰撞
    SPAWN_Z="$(python3 - <<PY
z=float("$SPAWN_Z")
print(f"{z + 0.15:.3f}")
PY
)"
    log_info "玉米田 spawn: x=$SPAWN_X y=$SPAWN_Y z=$SPAWN_Z yaw=$SPAWN_YAW"
    ;;
  *)
    log_error "--scene 必须是 single、dual、maize、complex_water、complex_clutter 或 complex_mixed（当前: $SCENE）"
    exit 1
    ;;
esac

if [ ! -f "$WORLD_FILE" ]; then
  log_error "找不到场景 world: $WORLD_FILE"
  exit 1
fi

log_step "启动 Gazebo 场景 + TomatoBot（场景: $SCENE）..."
ros2 launch tomato_farm_simulator tomato_farm_world.launch.py \
  "world:=$WORLD_FILE" \
  "x:=$SPAWN_X" \
  "y:=$SPAWN_Y" \
  "z:=$SPAWN_Z" \
  "yaw:=$SPAWN_YAW" &
GAZEBO_PID=$!

log_info "等待仿真与机器人就绪..."
for i in $(seq 1 60); do
  if ros2 topic list 2>/dev/null | grep -q '/cmd_vel'; then
    log_info "检测到 /cmd_vel，机器人插件已就绪"
    break
  fi
  sleep 1
done

log_step "启动键盘控制..."
# 终端 stdin 读键必须前台运行；这里放到独立终端不可用时，改为提示手动启动
if [ -t 0 ]; then
  log_info "请另开一个终端执行: ros2 run tomato_bot_controller keyboard_control"
  log_info "（不要在本脚本后台启动键盘，否则 termios 读不到按键）"
else
  log_warn "当前无前台 TTY，跳过自动键盘启动"
fi
KEYBOARD_PID=""

RVIZ_CFG="$SCRIPT_DIR/src/tomato_bot_controller/config/tomato_bot_rviz.rviz"
if [ ! -f "$RVIZ_CFG" ]; then
  RVIZ_CFG="$SCRIPT_DIR/install/tomato_bot_controller/share/tomato_bot_controller/config/tomato_bot_rviz.rviz"
fi
if [ -f "$RVIZ_CFG" ]; then
  log_step "启动 RViz..."
  rviz2 -d "$RVIZ_CFG" &
  RVIZ_PID=$!
else
  log_warn "未找到 RViz 配置: $RVIZ_CFG"
fi

log_info "TomatoBot 测试系统已启动"
echo ""
echo "控制说明:"
echo "  另开终端并保持前台焦点后运行:"
echo "    source /opt/ros/humble/setup.bash"
echo "    source $SCRIPT_DIR/install/setup.bash"
echo "    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
echo "    ros2 run tomato_bot_controller keyboard_control"
echo "  W/S: 前进/后退"
echo "  A/D 或 Q/E: 左转/右转"
echo "  空格 或 X: 停止"
echo "  R/T: 线速度 ±10%，F/G: 角速度 ±10%"
echo "  Ctrl+C: 退出键盘节点"
echo ""
echo "也可另开终端发送速度指令:"
echo "  ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \"{linear: {x: 0.2}, angular: {z: 0.0}}\" -r 10"
echo ""
if [ "$SCENE" = "maize" ]; then
  echo "玉米田备注:"
  echo "  world: $WORLD_FILE"
  echo "  重新生成: ros2 run virtual_maize_field generate_world $MAIZE_CONFIG"
  echo "  PointGoal 请使用玉米田坐标系下的 goal（见 markers.csv / gt_map）"
  echo ""
fi
read -p "按 Enter 键退出..."
