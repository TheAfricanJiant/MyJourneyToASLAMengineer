"""Make Gazebo's wheels and IMU as imperfect as real ones, with noise that we know.

/odom -> /wheel_odom (speeds with noise)      /imu_raw -> /imu (turn rate with noise)
"""
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from my_robot.geometry import t2v, v2t

SIGMA_V = 0.05      # wheels, forward speed [m/s]
SIGMA_TURN = 0.2    # wheels, turn rate [rad/s]
SIGMA_GYRO = 0.02   # IMU, turn rate [rad/s]


class NoisySensors(Node):
    def __init__(self):
        super().__init__('noisy_sensors')
        # slip 0.1: the wheels report 10% more turning than there really is
        self.slip = self.declare_parameter('slip', 0.0).value
        self.rng = np.random.default_rng()
        self.pose, self.last = np.zeros(3), None
        self.wheels = self.create_publisher(Odometry, 'wheel_odom', 50)
        self.imu = self.create_publisher(Imu, 'imu', 50)
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(Imu, 'imu_raw', self.on_imu, qos_profile_sensor_data)

    def on_odom(self, msg):
        v = msg.twist.twist.linear.x + self.rng.normal(0, SIGMA_V)
        omega = msg.twist.twist.angular.z * (1 + self.slip) + self.rng.normal(0, SIGMA_TURN)
        now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.last is not None:  # the pose from the wheels alone, for comparison
            dt = now - self.last
            self.pose = t2v(v2t(self.pose) @ v2t([v * dt, 0, 0]) @ v2t([0, 0, omega * dt]))
        self.last = now

        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, omega
        covariance = np.zeros((6, 6))
        covariance[0, 0] = covariance[1, 1] = SIGMA_V ** 2
        covariance[5, 5] = SIGMA_TURN ** 2
        msg.twist.covariance = covariance.ravel().tolist()
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
        msg.pose.pose.orientation.z = np.sin(self.pose[2] / 2)
        msg.pose.pose.orientation.w = np.cos(self.pose[2] / 2)
        self.wheels.publish(msg)

    def on_imu(self, msg):
        msg.angular_velocity.z += self.rng.normal(0, SIGMA_GYRO)
        msg.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, SIGMA_GYRO ** 2]
        self.imu.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(NoisySensors())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
