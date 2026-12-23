import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import numpy as np
import math
import time

class GPSKalmanFilter:
    def __init__(self):
        # Initial State (Lat, Lon, Vel_Lat, Vel_Lon)
        self.state = np.zeros(4) 
        self.P = np.eye(4) * 1000.0
        self.F = np.eye(4)
        self.H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]])
        
        # --- TUNING DISINI ---
        noise_level = 0.000001  
        self.R = np.array([[noise_level, 0], [0, noise_level]])
        self.Q = np.eye(4) * 0.0000001

        self.last_time = None
        self.is_initialized = False

    def process(self, lat, lon):
        current_time = time.time()

        if not self.is_initialized:
            self.state[0] = lat
            self.state[1] = lon
            self.last_time = current_time
            self.is_initialized = True
            return lat, lon

        dt = current_time - self.last_time
        self.last_time = current_time

        self.F[0, 2] = dt
        self.F[1, 3] = dt

        # Predict
        self.state = np.dot(self.F, self.state)
        self.P = np.dot(np.dot(self.F, self.P), self.F.T) + self.Q

        # Update
        z = np.array([lat, lon])
        y = z - np.dot(self.H, self.state)
        S = np.dot(np.dot(self.H, self.P), self.H.T) + self.R
        K = np.dot(np.dot(self.P, self.H.T), np.linalg.inv(S))
        self.state = self.state + np.dot(K, y)
        I = np.eye(4)
        self.P = np.dot((I - np.dot(K, self.H)), self.P)

        return self.state[0], self.state[1]

class GPSFilterNode(Node):
    def __init__(self):
        super().__init__('gps_filter_node')
        
        self.kf = GPSKalmanFilter()
        
        # Titik referensi (0,0) untuk Rviz
        self.origin_lat = None
        self.origin_lon = None

        # Subscriber (Dengar data mentah)
        self.subscription = self.create_subscription(
            NavSatFix, 
            '/gps/fix', 
            self.listener_callback, 
            10
        )

        # Publisher (Kirim hasil filter & jalur)
        self.pub_filtered = self.create_publisher(NavSatFix, '/gps/filtered', 10)
        self.pub_path_raw = self.create_publisher(Path, '/path/raw', 10)
        self.pub_path_filter = self.create_publisher(Path, '/path/filtered', 10)

        # Path Messages
        self.path_raw_msg = Path()
        self.path_raw_msg.header.frame_id = "map"
        
        self.path_filter_msg = Path()
        self.path_filter_msg.header.frame_id = "map"

        self.get_logger().info("GPS Filter Node Started. Publishing paths to Rviz...")

    def latlon_to_xy(self, lat, lon):
        """Konversi Lat/Lon ke Meter (Relatif terhadap titik start)"""
        if self.origin_lat is None:
            self.origin_lat = lat
            self.origin_lon = lon
            return 0.0, 0.0
        
        R_EARTH = 6378137.0
        d_lat = math.radians(lat - self.origin_lat)
        d_lon = math.radians(lon - self.origin_lon)
        
        y = R_EARTH * d_lat
        x = R_EARTH * d_lon * math.cos(math.radians(self.origin_lat))
        return x, y

    def append_to_path(self, path_msg, x, y):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        path_msg.poses.append(pose)
        path_msg.header.stamp = self.get_clock().now().to_msg()
        return path_msg

    def listener_callback(self, msg):
        lat_raw = msg.latitude
        lon_raw = msg.longitude

        if abs(lat_raw) < 1e-6: return

        # 1. Proses Kalman
        lat_filter, lon_filter = self.kf.process(lat_raw, lon_raw)

        # 2. Publish Data Filtered (NavSatFix) - siapa tau butuh buat node lain
        filtered_msg = NavSatFix()
        filtered_msg.header = msg.header
        filtered_msg.latitude = lat_filter
        filtered_msg.longitude = lon_filter
        self.pub_filtered.publish(filtered_msg)

        # 3. Konversi ke Meter & Publish Path (Buat Rviz)
        x_raw, y_raw = self.latlon_to_xy(lat_raw, lon_raw)
        x_filter, y_filter = self.latlon_to_xy(lat_filter, lon_filter)

        self.path_raw_msg = self.append_to_path(self.path_raw_msg, x_raw, y_raw)
        self.path_filter_msg = self.append_to_path(self.path_filter_msg, x_filter, y_filter)

        self.pub_path_raw.publish(self.path_raw_msg)
        self.pub_path_filter.publish(self.path_filter_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GPSFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()