"""My SLAM as a ROS node: /scan and /estimate in, /map and the transform map -> odom out.

ros2 run my_robot slam_node          Watch /map in RViz, fixed frame: map
"""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from my_robot.geometry import inverse, t2v, v2t
from my_robot.grid_map import GridMap
from my_robot.house import AREA
from my_robot.my_slam import MySlam
from my_robot.recording import to_pose


class SlamNode(Node):
    def __init__(self):
        super().__init__('slam_node')
        self.slam, self.odom, self.scans, self.loops = MySlam(), None, [], 0
        self.grid = GridMap(*AREA)
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(OccupancyGrid, 'map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, 'estimate', self.on_odom, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 5)

    def on_odom(self, msg):
        self.odom = np.array(to_pose(msg))

    def on_scan(self, msg):
        if self.odom is None:
            return
        ranges, angles = np.array(msg.ranges), msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
        if self.slam.add(self.odom, ranges, angles):
            self.scans.append(ranges)
            if self.slam.loops > self.loops:  # the old poses moved: draw the whole map again
                self.loops = self.slam.loops
                self.get_logger().info(f'loop {self.loops} closed, {len(self.scans)} poses')
                self.grid = GridMap(*AREA)
                for pose, old in zip(self.slam.poses, self.scans):
                    self.grid.update(pose, old, angles)
            else:
                self.grid.update(self.slam.poses[-1], ranges, angles)
            self.publish_map(msg.header.stamp)
        # Where is the odometry frame on my map?
        x, y, theta = t2v(v2t(self.slam.where(self.odom)) @ inverse(v2t(self.odom)))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = msg.header.stamp, 'map', 'odom'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = np.sin(theta / 2), np.cos(theta / 2)
        self.tf.sendTransform(tf)

    def publish_map(self, stamp):
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = stamp, 'map'
        msg.info.resolution = self.grid.cell
        msg.info.height, msg.info.width = self.grid.l.shape
        msg.info.origin.position.x, msg.info.origin.position.y = self.grid.corner.tolist()
        msg.data = np.where(self.grid.l == 0, -1, 100 * self.grid.probabilities()).astype(np.int8).ravel().tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(SlamNode())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
