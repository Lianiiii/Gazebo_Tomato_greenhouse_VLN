#!/usr/bin/env bash
# 中文说明：启动 X-NavDP policy server（独立于 Isaac Lab，仅做 HTTP 推理）。
# 前置：conda navdp 环境已装 torch/diffusers/flask 等；checkpoint 已下载。
# 用法：
#   ./run_xnavdp_policy_server.sh
#   ./run_xnavdp_policy_server.sh --port 19999 --embodiment wheeled --device cuda:0
#   ./run_xnavdp_policy_server.sh --no-visualization
# 说明：
#   embodiment 选 wheeled(差速车 Dingo) / quadruped(Go2) / humanoid(G1)，
#   大棚 TomatoBot 为差速车，应使用 wheeled。
#   停止：Ctrl+C，或 curl -X POST http://127.0.0.1:<port>/shutdown

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
log_info()  { echo -e "${GREEN}[INFO]${NC}  $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

PORT=19999
EMBODIMENT="wheeled"
CHECKPOINT=""
DEVICE="cuda:0"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port)            PORT="$2"; shift 2 ;;
    --embodiment)      EMBODIMENT="$2"; shift 2 ;;
    --checkpoint)      CHECKPOINT="$2"; shift 2 ;;
    --device)          DEVICE="$2"; shift 2 ;;
    --xnavdp_root)     XNAVDP_ROOT="$2"; shift 2 ;;
    --no-visualization) EXTRA_ARGS+=("--no-visualization"); shift ;;
    -h|--help)
      echo "用法: $0 [--port 19999] [--embodiment wheeled|quadruped|humanoid]"
      echo "         [--checkpoint PATH] [--device cuda:0] [--xnavdp_root DIR] [--no-visualization]"
      exit 0
      ;;
    *) log_error "未知参数: $1"; exit 1 ;;
  esac
done

XNAVDP_ROOT="${XNAVDP_ROOT:-${SCRIPT_DIR}/../agri_navdp/NavDP/baselines/x-navdp}"
XNAVDP_ROOT="$(cd "${XNAVDP_ROOT}" && pwd)"
if [ -z "$CHECKPOINT" ]; then
  CHECKPOINT="${XNAVDP_ROOT}/checkpoints/x-navdp_posttrain.ckpt"
fi

if [ ! -f "$CHECKPOINT" ]; then
  log_error "找不到 checkpoint: $CHECKPOINT"
  exit 1
fi
if [ ! -f "${XNAVDP_ROOT}/eval/src/policy_server.py" ]; then
  log_error "找不到 X-NavDP 源码: ${XNAVDP_ROOT}/eval/src/policy_server.py"
  exit 1
fi

# 激活 conda navdp（兼容 miniconda / anaconda）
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

python - <<'PY'
import importlib.util
import sys
missing = [m for m in ("torch", "diffusers", "flask", "cv2", "imageio", "scipy")
           if importlib.util.find_spec(m) is None]
if missing:
    print("缺少依赖:", ", ".join(missing))
    sys.exit(1)
print("依赖检查通过")
PY

if (ss -lnt 2>/dev/null || netstat -lnt 2>/dev/null) | grep -qE "[:.]${PORT}[[:space:]]"; then
  log_error "端口 ${PORT} 已被占用，请先停止该端口上的进程或换 --port"
  exit 1
fi

cd "${XNAVDP_ROOT}"
export PYTHONPATH="${XNAVDP_ROOT}:${PYTHONPATH:-}"

log_info "启动 X-NavDP policy server ..."
log_info "  root=${XNAVDP_ROOT}"
log_info "  port=${PORT}  embodiment=${EMBODIMENT}  device=${DEVICE}"
log_info "  checkpoint=${CHECKPOINT}"
log_warn "首次 reset 会加载权重，约 10s；server 起来后客户端会自动重试"

exec python -m eval.src.policy_server \
  --port "$PORT" \
  --embodiment "$EMBODIMENT" \
  --checkpoint "$CHECKPOINT" \
  --device "$DEVICE" \
  "${EXTRA_ARGS[@]}"