#!/usr/bin/env bash
# 中文说明：安装无地图 TEB local-only baseline 依赖并编译 tomato_bot_nav2_baseline。
# 用法：./install_baseline_deps.sh
# 需要 sudo（脚本内使用已授权密码方式）；不改动 NavDP / 场景包。
#
# 说明：
# - 不用 set -u（ROS setup.bash 会读未定义的 AMENT_TRACE_SETUP_FILES）
# - 本机旧 setuptools 不支持 --editable，故 baseline 包不用 --symlink-install
# - TEB apt 不可用时再源码编；Humble cv_bridge 头文件是 .h 不是 .hpp，需补丁
# - 编译前尽量退出 conda，避免污染 CMake/OpenCV
# - 旧 SLAM/AMCL/DWA 全栈已废弃；本脚本只服务 ./run_teb_local.sh

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROS_DISTRO="humble"
SUDO_PASS="030628"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
log_info()  { echo -e "${GREEN}[INFO]${NC}  $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# 尽量退出 conda base，减少 CMake 找错 OpenCV/Python
if [ -n "${CONDA_DEFAULT_ENV:-}" ] && [ "${CONDA_DEFAULT_ENV}" != "" ]; then
  log_warn "检测到 conda 环境: ${CONDA_DEFAULT_ENV}；尝试 conda deactivate"
  if type conda >/dev/null 2>&1; then
    # 可能多层 activate，多退几次
    conda deactivate >/dev/null 2>&1 || true
    conda deactivate >/dev/null 2>&1 || true
  fi
fi

chmod +x \
  "$SCRIPT_DIR/run_teb_local.sh" \
  "$SCRIPT_DIR/rebuild_teb_only.sh" \
  "$SCRIPT_DIR/install_baseline_deps.sh" 2>/dev/null || true

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

log_info "apt update / install Nav2 controller + depth→scan + cv_bridge + TEB ..."
echo "$SUDO_PASS" | sudo -S apt-get update
set +e
echo "$SUDO_PASS" | sudo -S apt-get install -y \
  ros-${ROS_DISTRO}-navigation2 \
  ros-${ROS_DISTRO}-nav2-controller \
  ros-${ROS_DISTRO}-nav2-costmap-2d \
  ros-${ROS_DISTRO}-nav2-lifecycle-manager \
  ros-${ROS_DISTRO}-depthimage-to-laserscan \
  ros-${ROS_DISTRO}-cv-bridge \
  ros-${ROS_DISTRO}-vision-opencv \
  ros-${ROS_DISTRO}-libg2o \
  ros-${ROS_DISTRO}-teb-local-planner \
  ros-${ROS_DISTRO}-costmap-converter \
  ros-${ROS_DISTRO}-teb-msgs
APT_RC=$?
set -e
if [ "$APT_RC" -ne 0 ]; then
  log_warn "部分 apt 包失败（常见：无 teb-local-planner 源）；继续检查..."
fi

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

patch_costmap_converter_cv_bridge() {
  # Humble 发行版头文件为 cv_bridge/cv_bridge.h；上游 ros2 分支写成 .hpp
  local root="$SCRIPT_DIR/src/third_party/costmap_converter"
  [ -d "$root" ] || return 0
  log_info "补丁 costmap_converter: cv_bridge.hpp -> cv_bridge.h"
  find "$root" -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.cpp' \) \
    -print0 2>/dev/null \
    | xargs -0 sed -i 's|<cv_bridge/cv_bridge\.hpp>|<cv_bridge/cv_bridge.h>|g' \
      2>/dev/null || true
}

build_teb_from_source() {
  log_warn "apt 未提供 teb_local_planner，尝试源码编译到 src/third_party ..."
  mkdir -p "$SCRIPT_DIR/src/third_party"
  cd "$SCRIPT_DIR/src/third_party"

  if [ ! -d teb_local_planner ]; then
    git clone -b ros2-master --depth 1 \
      https://github.com/rst-tu-dortmund/teb_local_planner.git \
      || git clone -b humble --depth 1 \
      https://github.com/rst-tu-dortmund/teb_local_planner.git \
      || true
  fi
  if [ ! -d costmap_converter ]; then
    git clone -b ros2 --depth 1 \
      https://github.com/rst-tu-dortmund/costmap_converter.git || true
  fi

  cd "$SCRIPT_DIR"
  echo "$SUDO_PASS" | sudo -S apt-get install -y \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-vision-opencv \
    ros-${ROS_DISTRO}-libg2o || true
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO}/setup.bash"

  if [ ! -d src/third_party/teb_local_planner ]; then
    log_error "未能获取 TEB 源码"
    return 1
  fi

  patch_costmap_converter_cv_bridge
  ensure_teb_humble_controller_exception_shim
  patch_teb_humble_footprint_api
  rm -f "$SCRIPT_DIR/src/third_party/COLCON_IGNORE" 2>/dev/null || true

  # 清旧 TEB build，避免沿用失败缓存
  rm -rf \
    "$SCRIPT_DIR/build/teb_local_planner" \
    "$SCRIPT_DIR/build/teb_msgs" \
    "$SCRIPT_DIR/build/costmap_converter" \
    "$SCRIPT_DIR/build/costmap_converter_msgs" 2>/dev/null || true

  log_info "编译 third_party costmap_converter + teb_local_planner（可能较久）..."
  if colcon build \
      --packages-up-to teb_local_planner \
      --packages-ignore tomato_bot_nav2_baseline \
      --allow-overriding costmap_converter teb_local_planner; then
    # shellcheck disable=SC1091
    source "$SCRIPT_DIR/install/setup.bash"
    return 0
  fi

  log_error "TEB 源码编译失败；请检查日志后运行 ./rebuild_teb_only.sh"
  rm -rf \
    "$SCRIPT_DIR/install/costmap_converter" \
    "$SCRIPT_DIR/install/costmap_converter_msgs" \
    "$SCRIPT_DIR/install/teb_local_planner" \
    "$SCRIPT_DIR/install/teb_msgs" \
    "$SCRIPT_DIR/build/costmap_converter" \
    "$SCRIPT_DIR/build/costmap_converter_msgs" \
    "$SCRIPT_DIR/build/teb_local_planner" \
    "$SCRIPT_DIR/build/teb_msgs" 2>/dev/null || true
  touch "$SCRIPT_DIR/src/third_party/COLCON_IGNORE" 2>/dev/null || true
  return 1
}

ensure_teb_humble_controller_exception_shim() {
  # Humble 无 nav2_core/controller_exceptions.hpp；给 TEB 放本地垫片
  local shim_dir="$SCRIPT_DIR/src/third_party/teb_local_planner/teb_local_planner/include/nav2_core"
  local shim="$shim_dir/controller_exceptions.hpp"
  mkdir -p "$shim_dir"
  if [ -f "$shim" ]; then
    log_info "已存在 Humble TEB 垫片: $shim"
    return 0
  fi
  log_info "写入 Humble TEB 垫片: $shim"
  cat > "$shim" <<'EOF'
#ifndef NAV2_CORE__CONTROLLER_EXCEPTIONS_HPP_
#define NAV2_CORE__CONTROLLER_EXCEPTIONS_HPP_
#include <stdexcept>
#include <string>
namespace nav2_core {
class ControllerException : public std::runtime_error {
public:
  explicit ControllerException(const std::string & description)
  : std::runtime_error(description) {}
};
}  // namespace nav2_core
#endif
EOF
}

patch_teb_humble_footprint_api() {
  # Humble: calculateMinAndMaxDistances(footprint, min, max) 为 void；
  # ros2-master 写成返回 pair 的 std::tie 用法，需改成输出参数。
  local cpp="$SCRIPT_DIR/src/third_party/teb_local_planner/teb_local_planner/src/teb_local_planner_ros.cpp"
  [ -f "$cpp" ] || return 0
  if grep -q 'std::tie(.*)= nav2_costmap_2d::calculateMinAndMaxDistances' "$cpp"; then
    log_info "补丁 TEB footprint API -> Humble void 三参数形式"
    python3 - "$cpp" <<'PY'
import re, sys
path = sys.argv[1]
text = open(path, encoding='utf-8').read()
pat = re.compile(
    r'std::tie\(([^,]+),\s*([^)]+)\)\s*=\s*nav2_costmap_2d::calculateMinAndMaxDistances\(([^)]+)\);'
)
def repl(m):
    a, b, fp = m.group(1).strip(), m.group(2).strip(), m.group(3).strip()
    return (
        f'nav2_costmap_2d::calculateMinAndMaxDistances(\n'
        f'      {fp}, {a}, {b});'
    )
new, n = pat.subn(repl, text)
if n:
    open(path, 'w', encoding='utf-8').write(new)
    print(f'patched {n} occurrence(s)')
else:
    print('no std::tie footprint calls left')
PY
  else
    log_info "TEB footprint API 已是 Humble 形式（或无需补丁）"
  fi
}

# 清半残 install
if [ -d "$SCRIPT_DIR/install/costmap_converter" ] && \
   [ ! -f "$SCRIPT_DIR/install/costmap_converter/share/costmap_converter/local_setup.bash" ]; then
  log_warn "清理半残 install/costmap_converter ..."
  rm -rf "$SCRIPT_DIR/install/costmap_converter" \
         "$SCRIPT_DIR/install/costmap_converter_msgs" \
         "$SCRIPT_DIR/install/teb_local_planner" \
         "$SCRIPT_DIR/install/teb_msgs" 2>/dev/null || true
fi

TEB_OK=0
if ros2 pkg prefix teb_local_planner >/dev/null 2>&1; then
  TEB_OK=1
  log_info "已检测到 teb_local_planner: $(ros2 pkg prefix teb_local_planner)"
else
  set +e
  build_teb_from_source
  TEB_BUILD_RC=$?
  set -e
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
  if [ -f "$SCRIPT_DIR/install/setup.bash" ]; then
    set +e
    # shellcheck disable=SC1091
    source "$SCRIPT_DIR/install/setup.bash"
    set -e
  fi
  if ros2 pkg prefix teb_local_planner >/dev/null 2>&1; then
    TEB_OK=1
  elif [ "${TEB_BUILD_RC:-1}" -ne 0 ]; then
    log_warn "为避免半残包污染 workspace，可稍后手动处理 src/third_party"
  fi
fi

cd "$SCRIPT_DIR"
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [ -f install/setup.bash ]; then
  set +e
  # shellcheck disable=SC1091
  source install/setup.bash
  set -e
fi

log_info "清理 tomato_bot_nav2_baseline 旧 build/egg-info（避免 setuptools --uninstall 报错）..."
rm -rf \
  "$SCRIPT_DIR/build/tomato_bot_nav2_baseline" \
  "$SCRIPT_DIR/install/tomato_bot_nav2_baseline" \
  "$SCRIPT_DIR/src/tomato_bot_nav2_baseline"/*.egg-info 2>/dev/null || true

log_info "编译 tomato_bot_nav2_baseline（不用 --symlink-install）..."
colcon build --packages-select tomato_bot_nav2_baseline
# shellcheck disable=SC1091
source "$SCRIPT_DIR/install/setup.bash"

log_info "depthimage_to_laserscan 可执行文件:"
ls "/opt/ros/${ROS_DISTRO}/lib/depthimage_to_laserscan/" || true
log_info "tomato_bot_nav2_baseline: $(ros2 pkg prefix tomato_bot_nav2_baseline)"
if [ "$TEB_OK" -eq 1 ] || ros2 pkg prefix teb_local_planner >/dev/null 2>&1; then
  log_info "teb_local_planner: $(ros2 pkg prefix teb_local_planner)"
else
  log_warn "teb_local_planner 仍不可用；请 ./rebuild_teb_only.sh 后重试"
fi

log_info "完成。下一步见 src/tomato_bot_nav2_baseline/README.md"
log_info "仿真起来后：./run_teb_local.sh --goal_x <x> --goal_y <y>"
