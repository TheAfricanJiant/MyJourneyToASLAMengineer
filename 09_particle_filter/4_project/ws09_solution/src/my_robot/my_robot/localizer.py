"""My particle filter as a ROS node, to watch it in RViz:  ros2 run my_robot localizer house

In: /scan and /estimate (my filter of step 07). Out: /particles.
"""
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from my_robot.map_files import load_map
from my_robot.particle_filter import ParticleFilter
from my_robot.recording import to_pose


class Localizer(Node):
    def __init__(self, grid):
        super().__init__('localizer')
        self.pf = ParticleFilter(grid, particles=2000)
        self.now = self.last = None
        self.pub = self.create_publisher(PoseArray, 'particles', 10)
        self.create_subscription(Odometry, 'estimate', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 1)

    def on_odom(self, msg):
        self.now = np.array(to_pose(msg))

    def on_scan(self, msg):
        if self.now is None:
            return
        if self.last is not None:
            self.pf.predict(self.last, self.now)
        self.last = self.now
        self.pf.correct(np.array(msg.ranges), msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges)))

        out = PoseArray()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'map'
        for x, y, theta in self.pf.poses[::4]:
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            p.orientation.z, p.orientation.w = float(np.sin(theta / 2)), float(np.cos(theta / 2))
            out.poses.append(p)
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(Localizer(load_map(sys.argv[1])))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
