# Stall probe (diagnosis): VM/process freeze detector + receive times of bridge GT odom, /scan, /odom.
# Usage: stall_probe.py SECONDS OUT.npz
import sys, time, threading, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
DUR, OUT = float(sys.argv[1]), sys.argv[2]
freeze = []
def watch():
    last = time.monotonic()
    while True:
        time.sleep(0.005); now = time.monotonic()
        if now - last > 0.1: freeze.append((last, now - last))
        last = now
threading.Thread(target=watch, daemon=True).start()
rclpy.init(); n = rclpy.create_node('stall_probe')
rec = {k: [] for k in ('gt', 'scan', 'odom')}
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
q = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
n.create_subscription(Odometry, '/autodrive/roboracer_1/odom', lambda m: rec['gt'].append((time.monotonic(), time.time(), st(m.header), m.pose.pose.position.x, m.pose.pose.position.y)), q)
n.create_subscription(LaserScan, '/scan', lambda m: rec['scan'].append((time.monotonic(), time.time(), st(m.header), 0, 0)), q)
n.create_subscription(Odometry, '/odom', lambda m: rec['odom'].append((time.monotonic(), time.time(), st(m.header), m.pose.pose.position.x, m.pose.pose.position.y)), q)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR: rclpy.spin_once(n, timeout_sec=0.01)
np.savez(OUT, freeze=np.array(freeze).reshape(-1, 2), **{k: np.array(v).reshape(-1, 5) for k, v in rec.items()})
print('saved', {k: len(v) for k, v in rec.items()}, 'freezes', len(freeze))
