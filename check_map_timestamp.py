import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
import time

class MapChecker(Node):
    def __init__(self):
        super().__init__('map_checker')
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.cb, qos)
        self.start_time = time.time()
    def cb(self, msg):
        print(f"Map Stamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec}")
        print(f"Map Frame: {msg.header.frame_id}")
        import sys
        sys.exit(0)

rclpy.init()
node = MapChecker()
try:
    rclpy.spin(node)
except SystemExit:
    pass
