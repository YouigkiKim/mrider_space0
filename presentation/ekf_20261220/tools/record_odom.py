"""Usage: python3 record_odom.py OUT.csv [TOPIC]   (sim time on; stops 5 s after the last message)
Write t, x, y, yaw, vx, wz of an Odometry topic (default /odometry/filtered) to CSV."""
import sys, math, time, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
rclpy.init(); n = Node('odom_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
f = open(sys.argv[1], 'w'); f.write('t,x,y,yaw,vx,wz\n'); last = [None]
def cb(m):
    p = m.pose.pose; t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    f.write('%.4f,%.4f,%.4f,%.5f,%.4f,%.4f\n' % (t, p.position.x, p.position.y, yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
    last[0] = time.time()
n.create_subscription(Odometry, sys.argv[2] if len(sys.argv) > 2 else '/odometry/filtered', cb, 50)
t0 = time.time()
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.5)
    if (last[0] and time.time() - last[0] > 5) or (not last[0] and time.time() - t0 > 60): break
f.close(); print('done', sys.argv[1])
