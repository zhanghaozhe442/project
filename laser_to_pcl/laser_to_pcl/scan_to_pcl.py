import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from laser_geometry import LaserProjection

class LaserToPCL(Node):
    def __init__(self):
        super().__init__('laser_to_pcl')
        self.sub = self.create_subscription(LaserScan, '/scan', self.cb, 10)
        self.pub = self.create_publisher(PointCloud2, '/scan_pointcloud', 10)
        self.projector = LaserProjection()

    def cb(self, msg):
        self.pub.publish(self.projector.projectLaser(msg))

def main():
    rclpy.init()
    node = LaserToPCL()
    rclpy.spin(node)
