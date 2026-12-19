"""Listen to all filters at once, compare them with the true pose, and make a table and a picture."""
import time

import matplotlib
import numpy as np
import psutil
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

NAMES = {'wheel_odom': 'wheels only', 'my_ekf': 'my EKF', 'my_ukf': 'my UKF',
         'their_ekf': 'their EKF', 'their_ukf': 'their UKF'}


class Scoreboard(Node):
    def __init__(self):
        super().__init__('scoreboard')
        self.paths = {topic: [] for topic in ['ground_truth', *NAMES]}  # rows of time, x, y, theta
        self.cpu = {}
        for topic in self.paths:
            self.create_subscription(Odometry, topic, lambda msg, t=topic: self.on_pose(t, msg), 50)
        self.create_timer(2.0, self.measure_cpu)

    def on_pose(self, topic, msg):
        s, p, q = msg.header.stamp, msg.pose.pose.position, msg.pose.pose.orientation
        self.paths[topic].append((s.sec + 1e-9 * s.nanosec, p.x, p.y, 2 * np.arctan2(q.z, q.w)))

    def measure_cpu(self):
        for process in psutil.process_iter(['cmdline']):
            for topic in NAMES:
                if f'__node:={topic}' in (process.info['cmdline'] or []):
                    try:
                        used = sum(process.cpu_times()[:2])
                    except psutil.Error:
                        continue
                    now = time.time()
                    first = self.cpu.setdefault(topic, [now, used, now, used])
                    first[2:] = [now, used]

    def finish(self):
        truth = np.array(self.paths['ground_truth'])
        if len(truth) < 50:
            print('No true pose received')
            return
        fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5))
        a.plot(truth[:, 1], truth[:, 2], color='0.8', linewidth=7, label='true path')
        print(f'{"filter":12s} {"error [m]":>10s} {"at the end":>11s} {"angle [deg]":>12s} {"CPU [%]":>8s}')
        styles = (('tab:red', '-'), ('tab:blue', '-'), ('tab:green', '-'), ('tab:orange', '--'), ('k', ':'))
        for (topic, name), (color, line) in zip(NAMES.items(), styles):
            path = np.array(self.paths[topic])
            if len(path) < 50:
                print(f'{name:12s}   no data')
                continue
            path = path[(path[:, 0] >= truth[0, 0]) & (path[:, 0] <= truth[-1, 0])]
            # The true pose at exactly the same moments
            x, y = (np.interp(path[:, 0], truth[:, 0], truth[:, i]) for i in (1, 2))
            theta = np.interp(path[:, 0], truth[:, 0], np.unwrap(truth[:, 3]))
            error = np.hypot(path[:, 1] - x, path[:, 2] - y)
            angle = np.degrees((path[:, 3] - theta + np.pi) % (2 * np.pi) - np.pi)
            t0, c0, t1, c1 = self.cpu.get(topic, (0, 0, 1, 0))
            cpu = f'{100 * (c1 - c0) / max(t1 - t0, 1e-9):8.1f}' if topic in self.cpu else '       -'
            print(f'{name:12s} {np.sqrt(np.mean(error ** 2)):10.3f} {error[-1]:11.3f} '
                  f'{np.sqrt(np.mean(angle ** 2)):12.2f} {cpu}')
            a.plot(path[:, 1], path[:, 2], line, color=color, label=name)
            b.plot(path[:, 0] - truth[0, 0], error, line, color=color, label=name)
        a.set(xlabel='x [m]', ylabel='y [m]')
        a.axis('equal')
        b.set(xlabel='time [s]', ylabel='position error [m]')
        for ax in (a, b):
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig('scoreboard.png', dpi=110)
        print('Saved scoreboard.png')


def main():
    rclpy.init()
    node = Scoreboard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()


if __name__ == '__main__':
    main()
