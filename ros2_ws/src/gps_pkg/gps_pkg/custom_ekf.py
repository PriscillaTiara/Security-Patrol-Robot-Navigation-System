#!/usr/bin/env python3
"""
custom_ekf.py - Node Extended Kalman Filter (EKF) Buatan Sendiri (Custom EKF)
Dibuat untuk Tugas Akhir: Pembuktian Rumus Fusi Sensor (GPS + IMU + Odometri)
tanpa bergantung pada package black-box robot_localization.

State Vector (x):
  x = [px, py, theta]^T
  - px    : Posisi lokal Timur (meter)
  - py    : Posisi lokal Utara (meter)
  - theta : Orientasi Yaw ENU (radian, 0=Timur, pi/2=Utara, CCW)

Input Kontrol / Prediksi (u):
  - v     : Kecepatan linear maju (m/s) dari /odom_roda
  - omega : Kecepatan sudut yaw (rad/s) dari Gyro Z /imu/data_raw

Koreksi / Pengukuran (z):
  - GPS   : (x_gps, y_gps) dalam meter terhadap titik referensi awal
  - Yaw   : Orientasi dari Kompas /imu/data_raw atau /compass/heading_cf
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, Imu
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster


def normalize_angle(angle):
    """Membatasi sudut dalam rentang [-pi, pi] agar tidak terjadi lonjakan 360 -> 0."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class CustomEKFNode(Node):
    def __init__(self):
        super().__init__('custom_ekf_node')
        self.declare_parameter('pos_var', 16.0)     # Kovariansi GPS R fallback (meter^2)
        self.declare_parameter('pos_cov_scale', 1.0) # Faktor pengali kovariansi GPS
        self.declare_parameter('yaw_var', 0.015)    # Kovariansi Kompas R (rad^2)
        self.declare_parameter('predict_rate', 20.0) # Frekuensi Prediksi (Hz)
        self.declare_parameter('q_xy_rate', 0.8)    # Process noise rate posisi (m^2/s)
        self.declare_parameter('q_yaw_rate', 0.1)   # Process noise rate yaw (rad^2/s)
        self.declare_parameter('odom_scale', 1.0)   # Skala tambahan jika /odom_roda belum dikalibrasi

        self.pos_var = self.get_parameter('pos_var').value
        self.pos_cov_scale = self.get_parameter('pos_cov_scale').value
        self.yaw_var = self.get_parameter('yaw_var').value
        self.q_xy_rate = self.get_parameter('q_xy_rate').value
        self.q_yaw_rate = self.get_parameter('q_yaw_rate').value
        self.odom_scale = self.get_parameter('odom_scale').value
        rate = self.get_parameter('predict_rate').value

        self.x = np.zeros((3, 1))

        # Matriks Kovariansi Error Estimasi (P)
        self.P = np.diag([1.0, 1.0, 0.1])

        # Input kontrol terakhir
        self.v = 0.0       # linear velocity (m/s)
        self.omega = 0.0   # angular velocity (rad/s)
        self._yaw_initialized = False

        # Referensi Titik Awal GPS (Origin ENU)
        self.origin_lat = None
        self.origin_lon = None

        self.last_time = self.get_clock().now()
        self._start_time = self.last_time
        self.last_odom_time = self.get_clock().now()

        # True = pakai odometri roda; False = abaikan (untuk uji A/B di rosbag)
        self.declare_parameter('use_odom', True)
        self.use_odom = self.get_parameter('use_odom').value

        # A. Kecepatan dari Odometri 
        self.sub_odom = self.create_subscription(
            Odometry, '/odom_roda', self.cb_odom, 10
        )

        # B. Orientasi & Gyro dari IMU
        self.sub_imu = self.create_subscription(
            Imu, '/imu/data_raw', self.cb_imu, 10
        )

        # C. Posisi dari GPS
        self.sub_gps = self.create_subscription(
            NavSatFix, '/gps/fix', self.cb_gps, 10
        )

        # publish hasil ekf nya ke topic 
        self.pub_odom = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.pub_gps_filt = self.create_publisher(NavSatFix, '/gps/filtered', 10)
        self.pub_heading = self.create_publisher(Float64, '/ekf/heading', 10)
        self.pub_path = self.create_publisher(Path, '/ekf/path', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'
        self._last_path_pos = None
        self._path_pub_tick = 0

        # Timer untuk siklus PREDIKSI EKF secara berkala
        self.timer = self.create_timer(1.0 / rate, self.prediction_step)

        self.get_logger().info(f"Custom EKF Node Aktif! pos_var={self.pos_var}")

    def prediction_step(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0.0 or dt > 0.5:
            return
        #kalau odometri tidak ada input selama 5 detik anggap robot diam
        if (now - self.last_odom_time).nanoseconds * 1e-9 > 0.5:
            self.v = 0.0

        theta = self.x[2, 0]
        v_eff = self.v * self.odom_scale

        # Model Kinematika Unicycle:
        # px(k)    = px(k-1) + v * cos(theta) * dt
        # py(k)    = py(k-1) + v * sin(theta) * dt
        # theta(k) = theta(k-1) + omega * dt
        self.x[0, 0] += v_eff * math.cos(theta) * dt
        self.x[1, 0] += v_eff * math.sin(theta) * dt
        self.x[2, 0] = normalize_angle(self.x[2, 0] + self.omega * dt)

        # Matriks Jacobian dari Model Kinematika (F = df/dx):
        # [ 1,  0, -v*sin(theta)*dt ]
        # [ 0,  1,  v*cos(theta)*dt ]
        # [ 0,  0,         1        ]
        F = np.array([
            [1.0, 0.0, -v_eff * math.sin(theta) * dt],
            [0.0, 1.0,  v_eff * math.cos(theta) * dt],
            [0.0, 0.0,  1.0]
        ])

        # Skalakan Q dengan dt; kunci posisi (ZUPT-like) saat robot diam setelah 5 detik awal
        elapsed_start = (now - self._start_time).nanoseconds * 1e-9
        is_stationary = (abs(v_eff) < 0.02) and (abs(self.omega) < 0.03)
        xy_factor = 0.0005 if (is_stationary and elapsed_start > 5.0) else 1.0
        Q = np.diag([
            self.q_xy_rate * dt * xy_factor,
            self.q_xy_rate * dt * xy_factor,
            self.q_yaw_rate * dt,
        ])

        # Update Kovariansi Prediksi: P = F * P * F^T + Q
        self.P = F @ self.P @ F.T + Q

        # Publish hasil secara periodik
        self.publish_estimates(now)

    #correction inpur drom gps (pose x, and pose y)
    def cb_gps(self, msg: NavSatFix):
        if msg.latitude == 0.0 or msg.status.status < 0:
            return

        # Simpan titik koordinat awal sebagai Origin (0,0)
        if self.origin_lat is None:
            self.origin_lat = msg.latitude
            self.origin_lon = msg.longitude
            self.get_logger().info(f"Origin GPS Diset: ({self.origin_lat}, {self.origin_lon})")
            return

        # Konversi Lat, Lon -> Koordinat Kartesian Lokal (Meter)
        dx = (msg.longitude - self.origin_lon) * 111320.0 * math.cos(math.radians(self.origin_lat))
        dy = (msg.latitude  - self.origin_lat) * 110574.0

        # Vektor Pengukuran GPS: z = [x_gps, y_gps]^T
        z = np.array([[dx], [dy]])

        # Matriks Observasi GPS: H = [1 0 0; 0 1 0]
        H = np.array([
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0]
        ])

        # Matriks Kovariansi Pengukuran GPS (R)
        cov_val = (msg.position_covariance[0] if msg.position_covariance[0] > 0 else self.pos_var) * self.pos_cov_scale

        # --- RUMUS STANDAR KALMAN FILTER UPDATE ---
        # 1. Inovasi (Residual): y = z - H * x
        y = z - (H @ self.x)

        # Innovation Gating: Jika posisi GPS tiba-tiba loncat > 5.0m dari posisi robot saat ini,
        # naikkan kovariansi secara kuadratis agar robot tidak terbanting keluar jalur jalan
        innov_dist = math.hypot(y[0, 0], y[1, 0])
        if innov_dist > 5.0:
            cov_val = cov_val * ((innov_dist / 3.0) ** 2)

        R = np.diag([cov_val, cov_val])

        # 2. Kovariansi Inovasi: S = H * P * H^T + R
        S = H @ self.P @ H.T + R

        # 3. Kalman Gain: K = P * H^T * inv(S)
        K = self.P @ H.T @ np.linalg.inv(S)

        # 4. Koreksi State: x = x + K * y
        self.x = self.x + (K @ y)
        self.x[2, 0] = normalize_angle(self.x[2, 0])

        # 5. Koreksi Kovariansi: P = (I - K * H) * P
        I = np.eye(3)
        self.P = (I - K @ H) @ self.P

    # ===============================================================
    # TAHAP 2B: KOREKSI IMU / KOMPAS (Pengukuran Orientasi Yaw)
    # ===============================================================
    def cb_imu(self, msg: Imu):
        # Update input kontrol laju putar (omega) dari Gyroscope Z
        self.omega = msg.angular_velocity.z

        # Ambil Yaw dari Orientasi Quaternion
        q = msg.orientation
        if q.w == 1.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return  # Belum diinisialisasi

        # Konversi Quaternion ke Yaw (ENU radian)
        yaw_meas = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if not self._yaw_initialized:
            self.x[2, 0] = yaw_meas
            self._yaw_initialized = True
            return

        # Pengukuran Kompas: z = [yaw]
        z = np.array([[yaw_meas]])
        H = np.array([[0.0, 0.0, 1.0]])
        R = np.array([[self.yaw_var]])

        # Inovasi dengan Angle Normalization
        y = np.array([[normalize_angle(z[0, 0] - self.x[2, 0])]])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + (K @ y)
        self.x[2, 0] = normalize_angle(self.x[2, 0])
        self.P = (np.eye(3) - K @ H) @ self.P

    def cb_odom(self, msg: Odometry):
        # Update kecepatan maju linier (v) dari odometri roda
        self.v = msg.twist.twist.linear.x if self.use_odom else 0.0
        self.last_odom_time = self.get_clock().now()

    def publish_estimates(self, stamp):
        px = float(self.x[0, 0])
        py = float(self.x[1, 0])
        yaw = float(self.x[2, 0])
        stamp_msg = stamp.to_msg()
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        # 1. Publish /odometry/filtered
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp_msg
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.pose.pose.position.x = px
        odom_msg.pose.pose.position.y = py
        odom_msg.pose.pose.position.z = 0.0

        # Euler Yaw -> Quaternion
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = self.v
        odom_msg.twist.twist.angular.z = self.omega
        self.pub_odom.publish(odom_msg)

        # 1b. Publish TF odom -> base_link (untuk RViz2 / Mapviz)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp_msg
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = px
        tf_msg.transform.translation.y = py
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # 1c. Publish /ekf/path (garis trajectory di RViz2)
        self.path_msg.header.stamp = stamp_msg
        moved = (
            self._last_path_pos is None
            or math.hypot(px - self._last_path_pos[0], py - self._last_path_pos[1]) >= 0.05
        )
        if moved:
            pose = PoseStamped()
            pose.header.stamp = stamp_msg
            pose.header.frame_id = 'odom'
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            self.path_msg.poses.append(pose)
            if len(self.path_msg.poses) > 20000:
                self.path_msg.poses.pop(0)
            self._last_path_pos = (px, py)

        self._path_pub_tick += 1
        if moved or (self._path_pub_tick % 10 == 0):
            self.pub_path.publish(self.path_msg)

        # 2. Publish /gps/filtered (untuk plot_bag.py)
        if self.origin_lat is not None:
            gps_msg = NavSatFix()
            gps_msg.header.stamp = stamp_msg
            gps_msg.header.frame_id = 'gps_link'
            gps_msg.status.status = 0
            # Konversi kembali meter lokal -> Latitude, Longitude
            gps_msg.latitude = self.origin_lat + (py / 110574.0)
            gps_msg.longitude = self.origin_lon + (px / (111320.0 * math.cos(math.radians(self.origin_lat))))
            self.pub_gps_filt.publish(gps_msg)

            # publish_estimates, setelah self.pub_odom.publish(odom_msg)
            h = Float64()
            h.data = (90.0 - math.degrees(yaw)) % 360.0     # ENU -> heading kompas (0 = utara, CW)
            self.pub_heading.publish(h)


def main(args=None):
    rclpy.init(args=args)
    node = CustomEKFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

