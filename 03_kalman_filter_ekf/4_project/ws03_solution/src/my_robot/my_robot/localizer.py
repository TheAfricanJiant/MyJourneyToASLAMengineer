"""ROS node around the filter: /odom_noisy and /landmarks in, /filter_pose out."""
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from my_robot.ekf import EKF
from my_robot.motion_model import get_motion
from my_robot.plots import TrackPlot, plot_run, summary  # helper: all the drawing
from my_robot.world import PILLARS


def to_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])


class Localizer(Node):
    NAME, KNOWN = 'EKF', True  # for the live window. KNOWN: am I told where the pillars are?
    BLIND = True  # the sensor is off for steps 100 to 150 (sim.launch.py blind:=true)

    def __init__(self):
        super().__init__('localizer')
        self.filter = EKF()
        self.odom = np.zeros(3)
        self.truth = None
        self.log = []
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'filter_pose', 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.create_subscription(Odometry, 'odom_noisy', self.on_odom, 100)
        self.create_subscription(Float64MultiArray, 'landmarks', self.on_landmarks, 10)
        self.plot = TrackPlot(self, self.log, self.NAME, self.KNOWN, self.BLIND)  # live window

    def on_truth(self, msg):
        self.truth = to_pose(msg)  # only to check the answer

    def on_odom(self, msg):
        new = to_pose(msg)
        self.filter.predict(get_motion(self.odom, new))
        self.odom = new

    def on_landmarks(self, msg):
        self.plot.seen = [int(n) for n in msg.data[::3]]
        for number, distance, bearing in np.reshape(msg.data, (-1, 3)):
            self.filter.correct(np.array([distance, bearing]), PILLARS[int(number)])
        self.publish()
        if self.truth is not None:
            self.log.append((self.truth, self.odom, self.filter.mu, self.filter.sigma))

    def publish(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        (x, y, theta), sigma = self.filter.mu[:3], self.filter.sigma[:3, :3]
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = np.sin(theta / 2), np.cos(theta / 2)
        cov = np.zeros((6, 6))
        cov[np.ix_([0, 1, 5], [0, 1, 5])] = sigma  # ROS order: x, y, z, roll, pitch, yaw
        msg.pose.covariance = cov.ravel().tolist()
        self.pub.publish(msg)

    def finish(self):
        if len(self.log) < 10:
            return
        odom, mine, inside = summary(self.log)
        print(f'average error: odometry {odom:.2f} m, EKF {mine:.2f} m. Inside the 95% ellipse: {inside:.0f}%')
        plot_run(self.log, 'EKF', 'ekf.png')


def main():
    rclpy.init()
    node = Localizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()


if __name__ == '__main__':
    main()
