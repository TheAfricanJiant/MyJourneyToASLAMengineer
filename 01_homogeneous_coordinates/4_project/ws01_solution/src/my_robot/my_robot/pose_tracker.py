"""Work out the robot's pose from its wheels, using only our own matrices."""
import matplotlib
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from my_robot.geometry import inverse, t2v, v2t

matplotlib.use('Agg')  # draw to a file, no window
import matplotlib.pyplot as plt  # noqa: E402

WHEEL_RADIUS = 0.05      # same numbers as in the URDF
WHEEL_SEPARATION = 0.28
RED_BOX = np.array([2.0, 1.0, 1.0])  # (x, y) in the world, plus the extra 1


class PoseTracker(Node):
    def __init__(self):
        super().__init__('pose_tracker')
        self.T = np.eye(3)         # my pose as a matrix: start at (0, 0, 0)
        self.old_wheels = None
        self.true_pose = None
        self.my_path, self.true_path = [], []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, 'joint_states', self.on_wheels, 10)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)
        self.create_timer(1.0, self.report)

    def on_wheels(self, msg):
        angle = dict(zip(msg.name, msg.position))
        wheels = np.array([angle['left_wheel_joint'], angle['right_wheel_joint']])
        if self.old_wheels is not None:
            # How far did each wheel roll since the last message?
            left, right = WHEEL_RADIUS * (wheels - self.old_wheels)
            # The same three numbers as in exercise 2: turn, drive, turn
            turn = (right - left) / WHEEL_SEPARATION
            r1, t, r2 = turn / 2, (left + right) / 2, turn / 2
            # Chain the three small transforms onto the pose
            self.T = self.T @ v2t([0, 0, r1]) @ v2t([t, 0, 0]) @ v2t([0, 0, r2])
        self.old_wheels = wheels

    def on_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.true_pose = np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        self.true_path.append(self.true_pose[:2])
        self.my_path.append(t2v(self.T)[:2])

    def report(self):
        if self.true_pose is None:
            return
        x, y, theta = t2v(self.T)
        tx, ty, ttheta = self.true_pose
        self.get_logger().info(f'pose: mine ({x:.2f}, {y:.2f}, {np.degrees(theta):.0f} deg)  '
                               f'true ({tx:.2f}, {ty:.2f}, {np.degrees(ttheta):.0f} deg)')
        # World to robot needs the inverse (question 2)
        box = inverse(self.T) @ RED_BOX
        try:
            tf = self.tf_buffer.lookup_transform('base_footprint', 'red_box', Time()).transform.translation
            self.get_logger().info(f'red box from the robot: mine ({box[0]:.2f}, {box[1]:.2f})  '
                                   f'tf2 ({tf.x:.2f}, {tf.y:.2f})')
        except TransformException:
            pass

    def save_plot(self):
        if not self.my_path:
            return
        fig, ax = plt.subplots(figsize=(7, 5))
        ax.plot(*np.array(self.true_path).T, color='0.7', linewidth=7, label='true path (Gazebo)')
        ax.plot(*np.array(self.my_path).T, color='tab:blue', linewidth=2, label='my matrices')
        ax.plot(*RED_BOX[:2], 's', color='tab:red', markersize=14, label='red box')
        ax.set(xlabel='x [m]', ylabel='y [m]', title='Pose from my own wheel odometry')
        ax.axis('equal')
        ax.grid(alpha=0.3)
        ax.legend()
        fig.savefig('path.png', dpi=130, bbox_inches='tight')
        print('Saved path.png')


def main():
    rclpy.init()
    node = PoseTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save_plot()


if __name__ == '__main__':
    main()
