"""Usage: python3 extract_bag.py BAG_DIR OUT.npz   (after source /opt/ros/humble + ros2_ws/install)
Pull the EKF inputs and outputs out of a rosbag2 (sqlite3) into numpy arrays:
imu (t, yaw, gyro_z), wheel odometry (t, x, y, yaw, vx, wz), live /odometry/filtered (t, x, y, yaw),
/mitt/dbw/status (t, steering, wheel_speed, mode, faults) and /scan (t, ranges) for the videos."""
import sys, math, numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ['/imu/data', '/ackermann_steering_controller/odometry', '/odometry/filtered', '/mitt/dbw/status', '/scan']
r.set_filter(rosbag2_py.StorageFilter(topics=want))
cls = {t: get_message(types[t]) for t in want}
imu, wh, ekf, st, sc_t, sc_r = [], [], [], [], [], []
scan_meta = None
while r.has_next():
    topic, data, tbag = r.read_next(); m = deserialize_message(data, cls[topic]); t = tbag * 1e-9
    if topic == '/imu/data': imu.append((t, yaw(m.orientation), m.angular_velocity.z))
    elif topic == '/ackermann_steering_controller/odometry':
        p = m.pose.pose; wh.append((t, p.position.x, p.position.y, yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
    elif topic == '/odometry/filtered':
        p = m.pose.pose; ekf.append((t, p.position.x, p.position.y, yaw(p.orientation)))
    elif topic == '/mitt/dbw/status':
        st.append((t, m.steering_angle, m.wheel_speed, m.mode, m.faults))
    elif topic == '/scan':
        sc_t.append(t); sc_r.append(np.asarray(m.ranges, dtype=np.float32))
        scan_meta = (m.angle_min, m.angle_increment, m.range_min, m.range_max, m.header.frame_id)
n = max(len(x) for x in sc_r); R = np.full((len(sc_r), n), np.nan, np.float32)
for i, x in enumerate(sc_r): R[i, :len(x)] = x
np.savez_compressed(sys.argv[2], imu=np.array(imu), wheel=np.array(wh), ekf_live=np.array(ekf), status=np.array(st),
                    scan_t=np.array(sc_t), scan_r=R, scan_meta=np.array(scan_meta[:4]), scan_frame=scan_meta[4])
print('imu', len(imu), 'wheel', len(wh), 'ekf', len(ekf), 'status', len(st), 'scan', len(sc_t), scan_meta)
