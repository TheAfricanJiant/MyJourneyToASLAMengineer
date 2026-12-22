"""Turn the MIT CSAIL laser log (CARMEN format) into a ROS 2 recording:

ros2 run my_robot carmen_to_bag csail.log csail

The poses in this log were already corrected by somebody's SLAM. They are my "truth".
For the odometry I add the drift that real wheels have, otherwise there is nothing to solve.
"""
import sys

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from my_robot.geometry import relative, t2v, v2t

TOO_LONG = 0.02    # the wheels say 2% more than the true distance
SIGMA_TURN = 0.02  # random turning error in every step [rad], about 1 degree

TOPICS = {'/clock': 'rosgraph_msgs/msg/Clock', '/scan': 'sensor_msgs/msg/LaserScan', '/tf': 'tf2_msgs/msg/TFMessage',
          '/estimate': 'nav_msgs/msg/Odometry', '/wheel_odom': 'nav_msgs/msg/Odometry',
          '/ground_truth': 'nav_msgs/msg/Odometry'}


def read_log(path):
    """ROBOTLASER1 type start fov step max accuracy remission n ranges... m remissions... x y theta ... time host time"""
    scans = []
    for line in open(path):
        w = line.split()
        if w[0] != 'ROBOTLASER1':
            continue
        n = int(w[8])
        ranges = np.array(w[9:9 + n], float)
        rest = w[10 + n + int(w[9 + n]):]
        scans.append((float(w[-3]), float(w[2]), float(w[4]), ranges, np.array(rest[:3], float)))
    return scans


def add_drift(poses, seed=0):
    rng, result = np.random.default_rng(seed), [poses[0]]
    for a, b in zip(poses, poses[1:]):
        x, y, turn = relative(a, b)
        result.append(t2v(v2t(result[-1]) @ v2t([x * (1 + TOO_LONG), y * (1 + TOO_LONG), turn + rng.normal(0, SIGMA_TURN)])))
    return np.array(result)


def odometry(pose, stamp, frame):
    msg = Odometry()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, frame, 'base_footprint'
    msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = np.sin(pose[2] / 2), np.cos(pose[2] / 2)
    return msg


def transform(pose, stamp, parent, child):
    tf = TransformStamped()
    tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, parent, child
    tf.transform.translation.x, tf.transform.translation.y = float(pose[0]), float(pose[1])
    tf.transform.rotation.z, tf.transform.rotation.w = np.sin(pose[2] / 2), np.cos(pose[2] / 2)
    return tf


def main():
    scans = read_log(sys.argv[1])
    truth = np.array([s[4] for s in scans])
    drift = add_drift(truth)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=sys.argv[2], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    for i, (topic, kind) in enumerate(TOPICS.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, type=kind, serialization_format='cdr'))

    for k, (time, start, step, ranges, _) in enumerate(scans):
        ns = int((time - scans[0][0] + 1) * 1e9)
        stamp = Time(nanoseconds=ns).to_msg()
        scan = LaserScan(angle_min=start, angle_max=start + step * (len(ranges) - 1), angle_increment=step,
                         range_min=0.05, range_max=50.0)
        scan.header.stamp, scan.header.frame_id = stamp, 'laser'
        scan.ranges = np.where(ranges > 50, np.inf, ranges).astype(np.float32).tolist()
        both = TFMessage(transforms=[transform(drift[k], stamp, 'odom', 'base_footprint'),
                                     transform([0, 0, 0], stamp, 'base_footprint', 'laser')])
        for topic, msg in (('/clock', Clock(clock=stamp)), ('/tf', both), ('/estimate', odometry(drift[k], stamp, 'odom')),
                           ('/wheel_odom', odometry(drift[k], stamp, 'odom')),
                           ('/ground_truth', odometry(truth[k], stamp, 'world')), ('/scan', scan)):
            writer.write(topic, serialize_message(msg), ns)
    print(f'{len(scans)} scans, {np.hypot(*np.diff(truth[:, :2], axis=0).T).sum():.0f} m of driving -> {sys.argv[2]}')


if __name__ == '__main__':
    main()
