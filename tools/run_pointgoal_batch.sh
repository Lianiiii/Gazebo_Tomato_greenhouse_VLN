#!/usr/bin/env bash
# 中文说明：批量跑 N 轮 pointgoal 闭环验证，汇总成功率。
# 用法：tools/run_pointgoal_batch.sh <prefix> <n>
set -u
PREFIX="${1:-b}"
N="${2:-5}"
WS=/home/ylubt2204/tomato_ws

for i in $(seq 1 "$N"); do
  TAG="${PREFIX}${i}"
  echo "===== $TAG ====="
  "$WS/tools/run_pointgoal_trial.sh" "$TAG" 2>&1 | grep -E "^RESULT|^       " || true
done

echo
echo "===== 汇总 ====="
ok=0
for i in $(seq 1 "$N"); do
  TAG="${PREFIX}${i}"
  L="/tmp/trial_${TAG}.log"
  if grep -q "到达目标附近\|控制环判定到达" "$L" 2>/dev/null; then
    ok=$((ok+1))
    R=$(grep -c "C1 fallback rotate" "$L")
    S=$(grep -c "位置停滞" "$L")
    echo "$TAG: OK  rotate=$R stall=$S"
  else
    echo "$TAG: FAIL"
  fi
done
echo "成功率: $ok/$N"