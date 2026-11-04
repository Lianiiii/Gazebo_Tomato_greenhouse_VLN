#!/usr/bin/env bash
# 中文说明：一键启动 Agri PointGoal 评测（对齐 NavDP eval_pointgoal_wheeled.py CLI）。
# 前置：
#   1) ./run_tomato_bot_test.sh --scene single
#   2) NavDP server 已在 --port 启动（默认 8888）
# 用法：
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato --scene_index 0
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy --safe_mode critic
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/middle --num_episodes 6
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/high --safe_mode fused
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/high --safe_mode clearance
#   ./run_eval_pointgoal.sh --scene_dir ./assets/agri_scenes/single_tomato/easy --episode_start 15 --num_episodes 4 --no_server_video
# --safe_mode: raw(默认原始NavDP) / critic / clearance / fused
# --no_server_video: 评测时关闭 NavDP server 自动回放 mp4（server 默认仍开）
# scene_index 对应排序后子目录：easy=0, high=1, middle=2（字典序）

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROS_DISTRO="humble"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
log_info()  { echo -e "${GREEN}[INFO]${NC}  $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# 激活 conda navdp
if [ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]; then
  # shellcheck disable=SC1091
  source "$HOME/miniconda3/etc/profile.d/conda.sh"
elif [ -f "$HOME/anaconda3/etc/profile.d/conda.sh" ]; then
  # shellcheck disable=SC1091
  source "$HOME/anaconda3/etc/profile.d/conda.sh"
elif [ -f "/opt/conda/etc/profile.d/conda.sh" ]; then
  # shellcheck disable=SC1091
  source "/opt/conda/etc/profile.d/conda.sh"
else
  log_error "找不到 conda.sh，请先手动 conda activate navdp"
  exit 1
fi

conda activate navdp
log_info "已激活 conda 环境: navdp"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

cd "${SCRIPT_DIR}"
log_info "启动 eval_pointgoal_wheeled.py ..."
log_warn "请勿同时运行 keyboard_control / 单点 pointgoal 客户端"
exec python3 "${SCRIPT_DIR}/eval_pointgoal_wheeled.py" "$@"
