import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Header
import math

class SerialImuGps(Node):
    def __init__(self):
        super().__init__('serial_imu_gps')

        self.ser = serial.Serial('/dev/ttyACM0', 57600, timeout=1)

        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.gps_pub = self.create_publisher(NavSatFix, '/gps/raw', 10)

        self.timer = self.create_timer(0.05, self.read_serial)

    def read_serial(self):
        line = self.ser.readline().decode(errors='ignore').strip()
        if not line.startswith("START"):
            return

        try:
            _, lat, lon, ax, ay, az, gx, gy, gz = line.split(',')

            now = self.get_clock().now().to_msg()

            # --- GPS ---
            gps = NavSatFix()
            gps.header.stamp = now
            gps.header.frame_id = "gps_link"
            gps.latitude = float(lat)
            gps.longitude = float(lon)
            gps.altitude = 0.0
            gps.status.status = 0
            gps.status.service = 1
            self.gps_pub.publish(gps)

            # --- IMU ---
            imu = Imu()
            imu.header.stamp = now
            imu.header.frame_id = "imu_link"

            imu.linear_acceleration.x = float(ax)
            imu.linear_acceleration.y = float(ay)
            imu.linear_acceleration.z = float(az)

            imu.angular_velocity.x = float(gx)
            imu.angular_velocity.y = float(gy)
            imu.angular_velocity.z = float(gz)

            self.imu_pub.publish(imu)

        except Exception as e:
            self.get_logger().warn(f"Parse error: {e}")

def main():
    rclpy.init()
    node = SerialImuGps()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
