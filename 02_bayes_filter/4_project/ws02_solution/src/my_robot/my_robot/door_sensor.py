"""/side_range -> /door. The distance sensor looks left: far away means an open door."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from my_robot.corridor import P_DOOR_AT_DOOR, P_DOOR_AT_WALL

WALL_IS_CLOSER_THAN = 1.0  # [m]. The wall is about 0.5 m away


class DoorSensor(Node):
    def __init__(self):
        super().__init__('door_sensor')
        self.rng = np.random.default_rng()
        self.pub = self.create_publisher(Bool, 'door', 10)
        self.create_subscription(LaserScan, 'side_range', self.on_range, qos_profile_sensor_data)

    def on_range(self, msg):
        distance = msg.ranges[len(msg.ranges) // 2]  # inf when nothing is hit
        really_door = distance > WALL_IS_CLOSER_THAN
        # Gazebo's sensor is too good, so make it as bad as the one on sheet 2
        says_door = self.rng.random() < (P_DOOR_AT_DOOR if really_door else P_DOOR_AT_WALL)
        self.pub.publish(Bool(data=bool(says_door)))


def main():
    rclpy.init()
    try:
        rclpy.spin(DoorSensor())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
