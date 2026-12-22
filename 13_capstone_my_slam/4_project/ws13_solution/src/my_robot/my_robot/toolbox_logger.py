"""Save what slam_toolbox finds: its poses (toolbox.csv) and its last map (toolbox.pgm, toolbox.yaml)."""
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from my_robot.grid_map import GridMap, log_odds
from my_robot.map_files import save_map
from my_robot.recording import seconds, to_pose


class ToolboxLogger(Node):
    def __init__(self):
        super().__init__('toolbox_logger')
        self.poses, self.map = [], None
        self.create_subscription(PoseWithCovarianceStamped, 'pose', lambda m: self.poses.append([seconds(m), *to_pose(m)]), 10)
        self.create_subscription(OccupancyGrid, 'map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_map(self, msg):
        self.map = msg

    def finish(self):
        if self.map is None or not self.poses:
            return print('Nothing from slam_toolbox')
        info = self.map.info
        data = np.array(self.map.data).reshape(info.height, info.width)
        grid = GridMap(info.origin.position.x, info.origin.position.y, info.width * info.resolution,
                       info.height * info.resolution, info.resolution)
        grid.l = np.where(data > 65, log_odds(0.99), np.where(data >= 0, log_odds(0.01), 0.0))
        save_map(grid, 'toolbox')
        np.savetxt('toolbox.csv', self.poses, delimiter=',', fmt='%.4f')
        print(f'Saved toolbox.csv ({len(self.poses)} poses) and the map')


def main():
    rclpy.init()
    node = ToolboxLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.finish()


if __name__ == '__main__':
    main()
