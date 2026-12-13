import sys, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node('t3_probe')
got = {'car': False, 'scan': False}
n.create_subscription(Odometry, '/car_state/odom', lambda m: got.__setitem__('car', True), 10)
n.create_subscription(LaserScan, '/scan', lambda m: got.__setitem__('scan', True),
                      QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
import time
t0 = time.time()
while time.time() - t0 < float(sys.argv[1] if len(sys.argv) > 1 else 40):
    rclpy.spin_once(n, timeout_sec=0.2)
    if all(got.values()):
        break
print('PROBE car_state=%s scan=%s -> %s' % (got['car'], got['scan'],
      'OK' if all(got.values()) else 'FAIL'))
rclpy.shutdown()
sys.exit(0 if all(got.values()) else 1)
