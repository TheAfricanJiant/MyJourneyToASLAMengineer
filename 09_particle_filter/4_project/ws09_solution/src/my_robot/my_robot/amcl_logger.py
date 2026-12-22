"""Start AMCL without telling it where the robot is, and write its error to amcl.csv."""
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Empty

from my_robot.recording import at_times, seconds


class AmclLogger(Node):
    def __init__(self):
        super().__init__('amcl_logger')
        self.truth, self.amcl, self.start = [], [], None
        self.spread = self.create_client(Empty, 'reinitialize_global_localization')
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 50)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_truth(self, msg):
        if self.start is None and self.spread.service_is_ready():
            self.start = seconds(msg)
            self.spread.call_async(Empty.Request())  # spread the particles over the whole map
        self.truth.append([seconds(msg), msg.pose.pose.position.x, msg.pose.pose.position.y])

    def on_amcl(self, msg):
        if self.start is not None:
            self.amcl.append([seconds(msg), msg.pose.pose.position.x, msg.pose.pose.position.y])

    def finish(self):
        if not self.amcl:
            return print('No pose from AMCL')
        truth, amcl = np.array(self.truth), np.array(self.amcl)
        error = np.hypot(*(at_times(amcl[:, 0], truth[:, 0], truth[:, 1:]) - amcl[:, 1:]).T)
        np.savetxt('amcl.csv', np.array([amcl[:, 0] - self.start, error]).T, delimiter=',', fmt='%.3f')
        print(f'Saved amcl.csv, {len(amcl)} poses')


def main():
    rclpy.init()
    node = AmclLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()


if __name__ == '__main__':
    main()
