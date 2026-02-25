# lidar_module.py
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class LidarLogic(Node):
    def __init__(self):
        super().__init__('lidar_logic')
        self.front_distance = None

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

    def scan_callback(self, msg):
        center_index = int((0.0 - msg.angle_min) / msg.angle_increment)
        front_indices = range(center_index - 10, center_index + 10)

        front_distances = [
            msg.ranges[i]
            for i in front_indices
            if 0 <= i < len(msg.ranges) and not math.isinf(msg.ranges[i])
        ]

        if front_distances:
            self.front_distance = min(front_distances)
