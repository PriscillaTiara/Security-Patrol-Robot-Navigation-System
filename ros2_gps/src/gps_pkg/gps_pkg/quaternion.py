import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32


def quat_to_yaw_deg(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


class HeadingTruthNode(Node):
    def __init__(self) -> None:
        super().__init__('heading_truth_node')
        self.sub_imu = self.create_subscription(
            Imu, '/imu/data_raw', self.imu_callback, 20
        )
        self.pub_heading = self.create_publisher(
            Float32, '/compass/heading', 20
        )

    def imu_callback(self, msg: Imu) -> None:
        yaw_deg = quat_to_yaw_deg(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        out = Float32()
        out.data = float((90.0 - yaw_deg) % 360.0)    # ENU -> heading kompas
        self.pub_heading.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeadingTruthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()