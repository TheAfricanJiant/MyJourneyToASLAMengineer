"""Drive a 1 m square: (move 1 m, turn 90 degrees) four times."""
import numpy as np 
import rclpy 
from geometry_msgs.msg import Twist 
from nav_msgs.msg import Odometry 
from rclpy.node import Node 

from my_robot.geometry import normalize_angle, relative 

LEGS = [('move', 1.0), ('turn', np.pi/2)] * 4

class DriveSquare(Node):
    def __init__(self):
        super().__init__('drive_square')
        self.leg = 0 
        self.start = None  #pose at teh start of this leg 
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_dom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])
        if self.start is None:
            self.start = pose 
        kind, goal = LEGS[self.leg]
        # Exercise 3(b): where am I now, seen from wherer this leg started?
        dx, _, dtheta = relative(self.start, pose)
        left = goal - dx if kind == 'move' else normalize_angle(goal - dtheta)

        twist = Twist()
        if left > 0.005:
            speed = min(1.5 * left + 0.02, 0.4 if kind == 'move' else 1.0) ## slow down near the goal
            if kind == 'move':
                twist.linear.x = speed 
            else:
                twist.angular.z = speed 
        else:
            self.get_logger().info(f'{kind} done')
            self.leg += 1 
            self.start = None
        self.cmd.publish(twist)
        if self.leg == len(LEGS):
            raise SystemExit 


def main():
    rclpy.init()
    try:
        rclpy.spin(DriveSquare())
    except (KeyboardInterrupt, SystemExit, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

