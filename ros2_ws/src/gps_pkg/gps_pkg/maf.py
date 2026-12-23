import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from collections import deque

class GPSMovingAverageFilter(Node):
    def __init__(self):
        super().__init__('gps_maf_filter')
        
        # Ukuran window Moving Average (bisa disesuaikan)
        self.window_size = 10
        
        # Queue/Buffer untuk menyimpan data history
        self.lat_buffer = deque(maxlen=self.window_size)
        self.lon_buffer = deque(maxlen=self.window_size)
        
        # Subscriber ke topik data asli GPS
        self.sub = self.create_subscription(
            NavSatFix,
            '/gps/fix',
            self.gps_callback,
            10
        )
        
        # Publisher untuk hasil data GPS yang sudah difilter
        self.pub = self.create_publisher(
            NavSatFix,
            '/gps/fix_filtered',
            10
        )
        
        self.get_logger().info(f'Node MAF GPS Berjalan! Window size: {self.window_size}')

    def gps_callback(self, msg: NavSatFix):
        # 1. Simpan data terbaru ke buffer
        self.lat_buffer.append(msg.latitude)
        self.lon_buffer.append(msg.longitude)
        
        # 2. Hitung rata-rata
        avg_lat = sum(self.lat_buffer) / len(self.lat_buffer)
        avg_lon = sum(self.lon_buffer) / len(self.lon_buffer)
        
        # 3. Buat pesan baru dengan koordinat yang sudah di-filter
        filtered_msg = NavSatFix()
        filtered_msg.header = msg.header  # Pertahankan timestamp & frame_id asli
        filtered_msg.status = msg.status
        filtered_msg.latitude = avg_lat
        filtered_msg.longitude = avg_lon
        filtered_msg.altitude = msg.altitude  # Altitude disalin langsung (atau bisa di-filter juga)
        filtered_msg.position_covariance = msg.position_covariance
        filtered_msg.position_covariance_type = msg.position_covariance_type
        
        # 4. Publish ke topik baru
        self.pub.publish(filtered_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GPSMovingAverageFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()