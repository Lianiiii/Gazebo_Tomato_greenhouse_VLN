#!/usr/bin/env bash
# 中文说明：仅重编 third_party TEB（跳过 apt）。用于补丁后快速迭代。
# 用法：./rebuild_teb_only.sh
# 前置：已跑过 install_baseline_deps 装好 cv_bridge/libg2o 等。

set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROS_DISTRO="humble"

# 尽量退出 conda
if [ -n "${CONDA_DEFAULT_ENV:-}" ]; then
  conda deactivate >/dev/null 2>&1 || true
  conda deactivate >/dev/null 2>&1 || true
fi

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd "$SCRIPT_DIR"

# 复用 install 脚本里的补丁逻辑：直接调用函数较麻烦，这里内联关键步骤
rm -f src/third_party/COLCON_IGNORE 2>/dev/null || true

# cv_bridge.hpp -> .h
if [ -d src/third_party/costmap_converter ]; then
  find src/third_party/costmap_converter -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.cpp' \) \
    -print0 2>/dev/null \
    | xargs -0 sed -i 's|<cv_bridge/cv_bridge\.hpp>|<cv_bridge/cv_bridge.h>|g' 2>/dev/null || true
fi

# ControllerException 垫片
SHIM_DIR=src/third_party/teb_local_planner/teb_local_planner/include/nav2_core
mkdir -p "$SHIM_DIR"
if [ ! -f "$SHIM_DIR/controller_exceptions.hpp" ]; then
  cat > "$SHIM_DIR/controller_exceptions.hpp" <<'EOF'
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
fi

# footprint API 补丁
CPP=src/third_party/teb_local_planner/teb_local_planner/src/teb_local_planner_ros.cpp
if [ -f "$CPP" ] && grep -q 'std::tie(.*)= nav2_costmap_2d::calculateMinAndMaxDistances' "$CPP"; then
  python3 - "$CPP" <<'PY'
import re, sys
path = sys.argv[1]
text = open(path, encoding='utf-8').read()
pat = re.compile(
    r'std::tie\(([^,]+),\s*([^)]+)\)\s*=\s*nav2_costmap_2d::calculateMinAndMaxDistances\(([^)]+)\);'
)
def repl(m):
    a, b, fp = m.group(1).strip(), m.group(2).strip(), m.group(3).strip()
    return f'nav2_costmap_2d::calculateMinAndMaxDistances(\n      {fp}, {a}, {b});'
new, n = pat.subn(repl, text)
open(path, 'w', encoding='utf-8').write(new)
print(f'patched {n}')
PY
fi

rm -rf build/teb_local_planner install/teb_local_planner 2>/dev/null || true

echo "[INFO] colcon build teb_local_planner ..."
colcon build \
  --packages-up-to teb_local_planner \
  --packages-ignore tomato_bot_nav2_baseline \
  --allow-overriding costmap_converter teb_local_planner

# shellcheck disable=SC1091
source install/setup.bash
echo "[INFO] teb_local_planner: $(ros2 pkg prefix teb_local_planner)"
