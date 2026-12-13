import time, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
rclpy.init(); n=Node('t3_now'); got=[]
n.create_subscription(Odometry,'/car_state/frenet/odom',lambda m: got.append(
    (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)),20)
t0=time.time()
while time.time()-t0 < 6: rclpy.spin_once(n, timeout_sec=0.2)
if got:
    s,d,vs = got[-1]
    print('current car state: s=%.3f  d=%.3f  vs=%.3f  (%d samples)'%(s,d,vs,len(got)))
    print('LOCALIZED OK' if abs(d)<0.7 else 'LOCALIZATION LOST (|d| far outside the ~0.5 m track half-width)')
else:
    print('no /car_state/frenet/odom')
rclpy.shutdown()
