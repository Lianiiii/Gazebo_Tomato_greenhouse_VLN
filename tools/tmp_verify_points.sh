#!/usr/bin/env bash
# 临时诊断：确认 /camera/points 与 TF，再启动 TEB 并看 costmap。
set +e
cd /home/ylubt2204/tomato_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

LOG=/tmp/teb_points_verify.log
: > "$LOG"

{
  echo "=== topics ==="
  timeout 5 ros2 topic list | rg -i 'points|scan|depth|costmap|odom|cmd_vel' | sort

  echo "=== points info ==="
  timeout 5 ros2 topic info /camera/points -v | head -60

  echo "=== points sample via python ==="
  /usr/bin/python3 - <<'PY'
import struct, time
import rclpy
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node = rclpy.create_node('tmp_points')
got = {}
def cb(msg):
    offs={f.name:f.offset for f in msg.fields}
    n=msg.width*msg.height
    zs=[]
    step=max(1,n//1500)
    for i in range(0,n,step):
        b=i*msg.point_step
        try:
            x=struct.unpack_from('<f', msg.data, b+offs['x'])[0]
            y=struct.unpack_from('<f', msg.data, b+offs['y'])[0]
            z=struct.unpack_from('<f', msg.data, b+offs['z'])[0]
        except Exception:
            continue
        if x==x and y==y and z==z:
            zs.append(z)
    got['frame']=msg.header.frame_id
    got['n']=n
    got['sampled']=len(zs)
    if zs:
        got['zmin']=min(zs); got['zmax']=max(zs)
node.create_subscription(PointCloud2,'/camera/points',cb,qos_profile_sensor_data)
t0=time.monotonic()
while time.monotonic()-t0<5 and not got:
    rclpy.spin_once(node,timeout_sec=0.1)
print(got or 'NO_POINTS')
node.destroy_node(); rclpy.shutdown()
PY

  echo "=== TF ==="
  /usr/bin/python3 - <<'PY'
import rclpy
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener
rclpy.init()
node=rclpy.create_node('tmp_tf')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
buf=Buffer(cache_time=Duration(seconds=10.0))
TransformListener(buf,node)
for _ in range(40):
    rclpy.spin_once(node,timeout_sec=0.1)
for a,b in [('odom','base_link'),('base_link','camera_link'),('camera_link','camera_depth_optical_frame'),('odom','camera_depth_optical_frame')]:
    try:
        t=buf.lookup_transform(a,b,rclpy.time.Time())
        tr=t.transform.translation
        print(f'OK {a}->{b}: ({tr.x:.3f},{tr.y:.3f},{tr.z:.3f})')
    except Exception as e:
        print(f'FAIL {a}->{b}: {e}')
node.destroy_node(); rclpy.shutdown()
PY
} | tee -a "$LOG"

echo "LOG=$LOG"
