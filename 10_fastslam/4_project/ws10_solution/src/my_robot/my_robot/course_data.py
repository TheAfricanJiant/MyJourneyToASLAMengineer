"""Run my Python EKF SLAM on the course data (sheet 4), to compare with Octave.

ros2 run my_robot course_data PATH/TO/sensor_data.dat
"""
import sys

import numpy as np

from my_robot.ekf_slam import EKFSlam


def read_data(path):
    steps = []
    for line in open(path):
        kind, *numbers = line.split()
        if kind == 'ODOMETRY':
            steps.append(([float(n) for n in numbers], []))
        else:
            steps[-1][1].append([float(n) for n in numbers])
    return steps[:-1]  # the Octave reader drops the last step too


def main():
    slam = EKFSlam(9, R=np.diag([0.1, 0.1, 0.01]), Q=(0.01, 0.01))  # the noise of sheet 4
    slam.sigma[:3, :3] = 0
    for motion, landmarks in read_data(sys.argv[1]):
        slam.predict(motion)
        slam.correct(landmarks)
    print('Final robot pose:', np.round(slam.mu[:3], 4))


if __name__ == '__main__':
    main()
