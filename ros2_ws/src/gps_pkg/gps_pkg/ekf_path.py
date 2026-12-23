import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped

class EKFPath(Node):
    def __init__(self):
        super().__init__('ekf_path')

        self.sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.cb,
            10
        )

        self.pub = self.create_publisher(Path, '/path/ekf', 10)

        self.path = Path()
        self.path.header.frame_id = 'odom'

    def cb(self, msg):
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose

        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(pose)

        if len(self.path.poses) > 2000:
            self.path.poses.pop(0)

        self.pub.publish(self.path)

def main():
    rclpy.init()
    rclpy.spin(EKFPath())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
