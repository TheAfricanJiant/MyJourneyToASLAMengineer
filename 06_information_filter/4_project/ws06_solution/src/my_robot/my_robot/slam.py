"""ROS node around EKF SLAM: /odom_noisy and /landmarks in, /filter_pose and a map picture out."""
import numpy as np
import rclpy

from my_robot.ekf_slam import EKFSlam
from my_robot.localizer import Localizer
from my_robot.plots import plot_map, summary
from my_robot.world import PILLARS


class Slam(Localizer):
    """Same topics as step 03, but this filter isn't told where the pillars are."""

    def __init__(self):
        super().__init__()
        self.filter = EKFSlam(len(PILLARS))
        self.last_seen = {}
        self.before = None  # the belief just before the loop closes

    def on_landmarks(self, msg):
        landmarks = np.reshape(msg.data, (-1, 3))
        step = len(self.log)
        for number in landmarks[:, 0].astype(int):
            if self.before is None and step - self.last_seen.get(number, step) > 50:
                self.before = (self.filter.mu.copy(), self.filter.sigma.copy(), set(self.filter.seen))
                self.get_logger().info(f'loop closed: I see pillar {number} again')
            self.last_seen[number] = step
        self.filter.correct(landmarks)
        self.publish()
        if self.truth is not None:
            self.log.append((self.truth, self.odom, self.filter.mu[:3].copy(), self.filter.sigma[:3, :3].copy()))

    def finish(self):
        if len(self.log) < 10:
            return
        f = self.filter
        odom, mine, _ = summary(self.log)
        errors = [np.hypot(*(f.mu[f.at(n)] - PILLARS[n])) for n in f.seen]
        print(f'average error: odometry {odom:.2f} m, SLAM {mine:.2f} m. '
              f'Pillars on my map: {len(f.seen)}, average error {np.mean(errors):.2f} m')
        after = (f.mu, f.sigma, f.seen)
        plot_map(self.log, self.before or after, after, 'slam.png')


def main():
    rclpy.init()
    node = Slam()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()


if __name__ == '__main__':
    main()
