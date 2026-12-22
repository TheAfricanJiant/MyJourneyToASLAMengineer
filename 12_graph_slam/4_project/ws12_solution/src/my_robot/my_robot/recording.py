"""Read one drive through the house. Steps 08 to 13 all use the same recording."""
import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState, LaserScan

TYPES = {'/scan': LaserScan, '/ground_truth': Odometry, '/wheel_odom': Odometry,
         '/estimate': Odometry, '/joint_states': JointState}


def seconds(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def to_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return [p.x, p.y, 2 * np.arctan2(q.z, q.w)]


def at_times(times, when, values):
    """Values at other times, with a straight line between two messages."""
    return np.array([np.interp(times, when, column) for column in np.array(values).T]).T


class Recording:
    """For every scan: time, ranges, and where the robot was (truth, filter, wheels)."""

    def __init__(self, path):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(TYPES)))
        messages = {topic: [] for topic in TYPES}
        while reader.has_next():
            topic, data, _ = reader.read_next()
            messages[topic].append(deserialize_message(data, TYPES[topic]))

        when = {topic: [seconds(m) for m in found] for topic, found in messages.items()}
        start = max(w[0] for topic, w in when.items() if w and topic != '/scan')
        end = min(w[-1] for topic, w in when.items() if w and topic != '/scan')
        scans = [m for m in messages['/scan'] if start <= seconds(m) <= end]
        self.time = np.array([seconds(m) for m in scans])
        self.ranges = np.array([m.ranges for m in scans])
        self.angles = scans[0].angle_min + scans[0].angle_increment * np.arange(len(scans[0].ranges))

        self.truth, self.filter, self.wheels = (
            self.poses(when[topic], messages[topic]) for topic in ('/ground_truth', '/estimate', '/wheel_odom'))
        joints = [[m.position[m.name.index(n)] for n in ('left_wheel_joint', 'right_wheel_joint')]
                  for m in messages['/joint_states'] if 'left_wheel_joint' in m.name]
        if joints:  # how far the two wheels have turned [rad], for step 11
            self.wheel_angles = at_times(self.time, when['/joint_states'], joints)

    def poses(self, when, messages):
        poses = np.array([to_pose(m) for m in messages])
        poses[:, 2] = np.unwrap(poses[:, 2])  # no jump from pi to -pi, so the line between two poses is right
        return at_times(self.time, when, poses)

    def __len__(self):
        return len(self.time)
