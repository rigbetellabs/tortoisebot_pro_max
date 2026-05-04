import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
import sys

class MapChecker(Node):
    def __init__(self):
        super().__init__('map_checker')
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.cb, qos)
    def cb(self, msg):
        import collections
        cnt = collections.Counter(msg.data)
        print("Map unique values:", dict(cnt))
        sys.exit(0)

rclpy.init()
node = MapChecker()
rclpy.spin(node)
