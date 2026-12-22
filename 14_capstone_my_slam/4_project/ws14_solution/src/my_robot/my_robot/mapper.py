"""Map while driving: /scan and a pose in, /map out. Watch it grow in RViz.

ros2 run my_robot mapper --ros-args -p pose:=ground_truth      (or estimate, or wheel_odom)
"""
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan

from my_robot.grid_map import GridMap
from my_robot.house import AREA
from my_robot.recording import at_times, seconds, to_pose


class Mapper(Node):
    def __init__(self):
        super().__init__('mapper')
        self.grid = GridMap(*AREA)
        self.poses = deque(maxlen=50)  # the last second: (time, x, y, theta)
        topic = self.declare_parameter('pose', 'estimate').value
        # "transient local": RViz also gets the last map when it starts late
        self.pub = self.create_publisher(OccupancyGrid, 'map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, topic, lambda m: self.poses.append([seconds(m), *to_pose(m)]), 50)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_timer(1.0, self.publish)

    def on_scan(self, msg):
        if len(self.poses) < 2:
            return
        poses = np.array(self.poses)
        poses[:, 3] = np.unwrap(poses[:, 3])
        pose = at_times(seconds(msg), poses[:, 0], poses[:, 1:])  # where was I at the moment of the scan?
        angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
        self.grid.update(pose, np.array(msg.ranges), angles)

    def publish(self):
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'odom'
        msg.info.resolution = self.grid.cell
        msg.info.height, msg.info.width = self.grid.l.shape
        msg.info.origin.position.x, msg.info.origin.position.y = self.grid.corner.tolist()
        p = self.grid.probabilities()
        msg.data = np.where(self.grid.l == 0, -1, 100 * p).astype(np.int8).ravel().tolist()  # -1 = unknown
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(Mapper())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
