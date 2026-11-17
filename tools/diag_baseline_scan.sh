#!/usr/bin/env bash
# 中文说明：诊断 baseline 深度→scan 与 TF（SLAM 建图前自检）。
# 用法：仿真 + ./run_baseline_slam.sh 已启动后执行：
#   ./tools/diag_baseline_scan.sh

set -e
SCRIPT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/install/setup.bash" 2>/dev/null || true
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

echo "=== topics ==="
ros2 topic list | rg 'scan|map$|/tf|depth|odom|cmd_vel' || true

echo "=== depthimage_to_laserscan params ==="
ros2 param get /depthimage_to_laserscan output_frame 2>/dev/null || echo "(node not up)"
ros2 param get /depthimage_to_laserscan range_min 2>/dev/null || true
ros2 param get /depthimage_to_laserscan range_max 2>/dev/null || true

echo "=== /scan finite ranges ==="
python3 - <<'PY'
import time
import rclpy
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node('diag_baseline_scan')
got = []

def cb(msg: LaserScan):
    fins = [r for r in msg.ranges if r == r and abs(r) != float('inf')]
    got.append({
        'frame': msg.header.frame_id,
        'stamp': f'{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}',
        'n': len(msg.ranges),
        'finite': len(fins),
        'min': min(fins) if fins else None,
        'max': max(fins) if fins else None,
        'angle_min': msg.angle_min,
        'angle_max': msg.angle_max,
        'range_min': msg.range_min,
        'range_max': msg.range_max,
    })

node.create_subscription(LaserScan, '/scan', cb, 10)
t0 = time.time()
while time.time() - t0 < 5.0 and not got:
    rclpy.spin_once(node, timeout_sec=0.2)

if not got:
    print('NO_SCAN')
else:
    d = got[0]
    print(
        f"frame={d['frame']} stamp={d['stamp']} n={d['n']} finite={d['finite']} "
        f"min={d['min']} max={d['max']} "
        f"angle=[{d['angle_min']:.3f},{d['angle_max']:.3f}] "
        f"range=[{d['range_min']:.2f},{d['range_max']:.2f}]"
    )
    if d['frame'] != 'camera_link':
        print('WARN: frame 应为 camera_link（不是 optical）')
    if d['finite'] == 0:
        print('WARN: 无有限距离；检查 depth / remapping / QoS')

node.destroy_node()
rclpy.shutdown()
PY

echo "=== TF (use_sim_time) ==="
timeout 4 ros2 run tf2_ros tf2_echo base_link camera_link --ros-args -p use_sim_time:=true 2>&1 | head -12 || true
timeout 4 ros2 run tf2_ros tf2_echo odom base_link --ros-args -p use_sim_time:=true 2>&1 | head -12 || true
timeout 4 ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true 2>&1 | head -12 || true

echo "=== done ==="
echo "期望：frame=camera_link 且 finite>0；稍加遥控后 map->base_link 可查到。"
