"""My filter of step 07 as a ROS node: /wheel_odom and /imu in, /estimate out, and the transform odom -> robot."""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from my_robot.fusion import EKF, OMEGA, THETA, V


class MyFilter(Node):
    def __init__(self):
        super().__init__('my_filter')
        self.filter = EKF()
        self.time = None
        self.pub = self.create_publisher(Odometry, 'estimate', 10)
        self.tf = TransformBroadcaster(self)  # new in step 08: RViz, AMCL and slam_toolbox need it
        self.create_subscription(Odometry, 'wheel_odom', self.on_wheels, 50)
        self.create_subscription(Imu, 'imu', self.on_imu, 50)

    def predict_to(self, stamp):
        """Predict from the last measurement to this one."""
        now = stamp.sec + 1e-9 * stamp.nanosec
        if self.time is None:
            self.time = now
        if now > self.time:
            self.filter.predict(now - self.time)
            self.time = now

    def on_wheels(self, msg):
        self.predict_to(msg.header.stamp)
        covariance = msg.twist.covariance
        self.filter.correct(V, msg.twist.twist.linear.x, covariance[0])
        self.filter.correct(OMEGA, msg.twist.twist.angular.z, covariance[35])
        self.publish(msg.header.stamp)

    def on_imu(self, msg):
        self.predict_to(msg.header.stamp)
        self.filter.correct(OMEGA, msg.angular_velocity.z, msg.angular_velocity_covariance[8])

    def publish(self, stamp):
        x, y, theta, v, omega = self.filter.mu
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, 'odom', 'base_footprint'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = np.sin(theta / 2), np.cos(theta / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, omega
        covariance = np.zeros((6, 6))
        covariance[np.ix_([0, 1, 5], [0, 1, 5])] = self.filter.sigma[:THETA + 1, :THETA + 1]
        msg.pose.covariance = covariance.ravel().tolist()
        self.pub.publish(msg)

        tf = TransformStamped(header=msg.header, child_frame_id='base_footprint')
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(tf)


def main():
    rclpy.init()
    try:
        rclpy.spin(MyFilter())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
