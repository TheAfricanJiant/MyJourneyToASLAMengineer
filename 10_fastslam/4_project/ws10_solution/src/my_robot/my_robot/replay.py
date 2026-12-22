"""Read a recording, and run any filter on it. Every filter gets exactly the same data."""
import time

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray

from my_robot.localizer import to_pose
from my_robot.motion_model import get_motion
from my_robot.world import PILLARS


def read_bag(path):
    """List of steps: (true pose, odometry pose, motion, landmarks)"""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    steps, truth, odom, motion = [], None, np.zeros(3), None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/ground_truth':
            truth = to_pose(deserialize_message(data, Odometry))
        elif topic == '/odom_noisy':
            new = to_pose(deserialize_message(data, Odometry))
            motion, odom = get_motion(odom, new), new
        elif topic == '/landmarks' and motion is not None and truth is not None:
            landmarks = np.reshape(deserialize_message(data, Float64MultiArray).data, (-1, 3))
            steps.append((truth, odom, motion, landmarks))
            motion = None
    return steps


def run(filter, steps):
    """Returns the log (for plots.py) and the time per step in milliseconds."""
    log, start = [], time.perf_counter()
    for truth, odom, motion, landmarks in steps:
        filter.predict(motion)
        for number, distance, bearing in landmarks:
            filter.correct(np.array([distance, bearing]), PILLARS[int(number)])
        log.append((truth, odom, filter.mu, filter.sigma))
    return log, 1000 * (time.perf_counter() - start) / len(steps)
