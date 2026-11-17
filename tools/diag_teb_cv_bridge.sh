#!/usr/bin/env bash
# 中文说明：诊断 TEB / cv_bridge 头文件与 third_party 状态。
# 用法：bash tools/diag_teb_cv_bridge.sh

set -eo pipefail
cd "$(dirname "$0")/.."

echo "CONDA_DEFAULT_ENV=${CONDA_DEFAULT_ENV:-none}"
type conda >/dev/null 2>&1 && conda info --envs | head -20 || true
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
echo "cv_bridge prefix: $(ros2 pkg prefix cv_bridge 2>/dev/null || echo MISSING)"
echo "==== find cv_bridge headers ===="
find /opt/ros/humble/include -iname '*cv_bridge*' 2>/dev/null | head -30 || true
echo "==== ls include/cv_bridge ===="
ls -la /opt/ros/humble/include/cv_bridge 2>/dev/null || true
ls -la /opt/ros/humble/include/cv_bridge/cv_bridge 2>/dev/null || true
echo "==== dpkg ===="
dpkg -l | grep -E 'ros-humble-cv-bridge|ros-humble-teb|ros-humble-costmap-converter|libg2o|teb-msgs' || true
echo "==== third_party ===="
ls -la src/third_party 2>/dev/null || true
ls src/third_party/teb_local_planner 2>/dev/null | head || true
test -f src/third_party/COLCON_IGNORE && echo HAS_COLCON_IGNORE || echo NO_IGNORE
echo "==== patched includes? ===="
grep -R "cv_bridge/cv_bridge" src/third_party/costmap_converter --include='*.h' --include='*.hpp' 2>/dev/null | head || true
