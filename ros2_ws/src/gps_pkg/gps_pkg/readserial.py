#!/usr/bin/env python3
# stm32_publisher.py
"""
Versi sederhana: HANYA menerima telemetri STM32 (UDP port 5001) lalu mem-publish ke ROS2.

  /gps/fix        sensor_msgs/NavSatFix   lat, lon (+ kovarians dari HDOP)
  /gps/hdop       std_msgs/Float32        HDOP
  /gps/satellites std_msgs/Int32          jumlah satelit (numSV)
  /imu/data_raw   sensor_msgs/Imu         accel, gyro, orientasi dari BNO08x
  /odom_roda      nav_msgs/Odometry       odometry dari encoder (butuh wheel_radius & track_width)

Catatan:
 * STM32 baru mengirim telemetri kalau ia menerima perintah. Karena itu node ini mengirim paket
   perintah "diam" (v=0, w=0) 50 Hz. Robot TIDAK bergerak dari node ini.
 * Jangan jalankan bersamaan dengan pc_controller (sama-sama memakai UDP port 5001).
"""
import math
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Float32, Int32
from sensor_msgs.msg import Joy

G = 9.80665
IMU_ACCEL_LSB_PER_G = 16384.0     # sama dengan protocol.h
IMU_GYRO_LSB_PER_DPS = 65.5

# Urutan field = TelemPacket di protocol.h (little-endian, tanpa padding), 77 byte
TELEM = struct.Struct('<BBBBIhh4i4h7h2h3hiiHHBBBBB')
# CmdPacket: magic0, magic1, seq, v, w, diag, chk  (9 byte)
CMD = struct.Struct('<BBBhhBB')
assert TELEM.size == 77 and CMD.size == 9

FLAG_IMU_OK = 0x01
FLAG2_GPS_OK = 0x01
FLAG2_MAG_OK = 0x04    # imu[3] berisi yawMagDeg x100 dari Rotation Vector 0x05


def xor8(data):
    x = 0
    for b in data:
        x ^= b
    return x


def parse_telem(data):
    """Bongkar paket telemetri -> dict, atau None kalau paket tidak valid."""
    if len(data) != TELEM.size or data[0] != 0xBB or data[1] != 0x66 or xor8(data[:-1]) != data[-1]:
        return None
    f = TELEM.unpack(data)
    return dict(flags=f[3], tick_ms=f[4],
                enc=f[7:11],            # FL, RL, FR, RR
                imu=f[15:22],           # ax, ay, az, temp, gx, gy, gz (mentah)
                att=f[24:27],           # roll, pitch, yaw (derajat x100)
                lat_e7=f[27], lon_e7=f[28], hdop100=f[29], hacc_dm=f[30],
                fix=f[31], nsv=f[32], flags2=f[33], gps_seq=f[34])


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)      # x, y, z, w


def gps_pos_var(hdop, hacc_m, fallback):
    """Kovarians posisi (m^2). Kurva HDOP sama dengan readserial.py."""
    if hdop is not None and hdop > 0.0:
        if hdop <= 1.2:
            var = max(4.0, (hdop * 2.5) ** 2)
        elif hdop <= 1.8:
            var = 15.0 * (hdop ** 2.5)
        else:
            var = 50.0 * (hdop ** 3.0)
        return min(var, 600.0)
    if hacc_m is not None and hacc_m > 0.0:
        return min(max(4.0, hacc_m ** 2), 600.0)
    return fallback


class WheelOdom:
    """Odometry diferensial dari hitungan encoder kumulatif (urutan FL, RL, FR, RR)."""

    def __init__(self):
        self.x = self.y = self.th = 0.0
        self._enc = None
        self._tick = None

    def update(self, enc, tick_ms, radius, track, cpr):
        """Return (v, w), atau None kalau belum ada pembanding / selang waktu tidak masuk akal."""
        if self._enc is None:
            self._enc, self._tick = list(enc), tick_ms
            return None
        dt = ((tick_ms - self._tick) & 0xFFFFFFFF) / 1000.0
        d = [enc[i] - self._enc[i] for i in range(4)]
        self._enc, self._tick = list(enc), tick_ms
        if dt <= 0.0 or dt > 2.0:
            return None
        per_count = 2.0 * math.pi * radius / cpr
        dl = (d[0] + d[1]) / 2.0 * per_count          # kiri  = FL + RL
        dr = (d[2] + d[3]) / 2.0 * per_count          # kanan = FR + RR
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / track
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        return ds / dt, dth / dt


class Stm32Publisher(Node):
    def __init__(self):
        super().__init__('stm32_publisher')

        self.declare_parameter('stm_ip', '192.168.0.50')
        self.declare_parameter('cmd_port', 5000)
        self.declare_parameter('telem_port', 5001)
        self.declare_parameter('wheel_radius', 0.1365)       # radius ban
        self.declare_parameter('track_width', 0.53)           # meter (kiri-kanan), WAJIB diisi
        self.declare_parameter('enc_cpr', 7.0 * 4.0 * 19.2)  # hitungan per putaran roda (config.h = 537.6)
        self.declare_parameter('odom_scale', 1.55)           # faktor kalibrasi kecepatan/jarak odometri roda
        self.declare_parameter('yaw_sign', 1.0)
        self.declare_parameter('yaw_offset_deg', 90.0)
        self.declare_parameter('mag_yaw_sign', 1.0)
        self.declare_parameter('mag_yaw_offset_deg', 0.0)
        self.declare_parameter('pos_var', 32.0)              # kovarians GPS cadangan
        self.declare_parameter('frame_gps', 'gps_link')
        self.declare_parameter('frame_imu', 'imu_link')
        self.declare_parameter('frame_odom', 'odom')
        self.declare_parameter('frame_base', 'base_link')
        self.declare_parameter('joy_axis_v', 1)        # axis stick maju/mundur
        self.declare_parameter('joy_axis_w', 0)        # axis stick kiri/kanan
        self.declare_parameter('joy_deadzone', 0.12)   # sama dengan input.cpp
        self.declare_parameter('cmd_timeout', 0.5)     # detik; lewat ini robot dihentikan

        self.pub_gps = self.create_publisher(NavSatFix, '/gps/fix', 10)
        self.pub_hdop = self.create_publisher(Float32, '/gps/hdop', 10)
        self.pub_sat = self.create_publisher(Int32, '/gps/satellites', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.pub_imu_mag = self.create_publisher(Imu, '/imu/data_mag', 10)
        self.pub_heading_mag = self.create_publisher(Float32, '/compass/heading_mag', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom_roda', 10)

        port = self.get_parameter('telem_port').value
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.bind(('0.0.0.0', port))
        except OSError as e:
            self.get_logger().error(f'gagal membuka UDP port {port}: {e} (pc_controller masih jalan?)')
            raise
        self.sock.setblocking(False)

        self.odom = WheelOdom()
        self._last_gps_seq = None
        self._cmd_seq = 0
        self._t_last_rx = 0.0
        self._cmd_v = 0.0
        self._cmd_w = 0.0
        self._t_cmd = 0.0
        self.create_subscription(Joy, '/joy', self._on_joy, 10)

        self.create_timer(0.005, self._poll)        # ambil paket yang masuk
        self.create_timer(0.02, self._keepalive)    # kirim perintah "diam" agar STM32 terus kirim telemetri
        self.create_timer(5.0, self._watchdog)
        self.get_logger().info(f'stm32_publisher aktif, mendengar UDP :{port}')

    # ---------------------------------------------------------------- jaringan
    def _on_joy(self, msg):
        av = self.get_parameter('joy_axis_v').value
        aw = self.get_parameter('joy_axis_w').value
        dz = self.get_parameter('joy_deadzone').value
        if len(msg.axes) <= max(av, aw):
            return

        def shape(a):                      # sama dengan axisNorm() di input.cpp
            if abs(a) < dz:
                return 0.0
            s = (abs(a) - dz) / (1.0 - dz)
            return s if a > 0 else -s

        self._cmd_v = shape(msg.axes[av])  # stick atas = maju (+)
        self._cmd_w = shape(msg.axes[aw])  # stick kiri = putar kiri (+)
        self._t_cmd = time.monotonic()

    def _keepalive(self):
        fresh = (time.monotonic() - self._t_cmd) < self.get_parameter('cmd_timeout').value
        v = self._cmd_v if fresh else 0.0
        w = self._cmd_w if fresh else 0.0
        v = max(-1.0, min(1.0, v))
        w = max(-1.0, min(1.0, w))
        pkt = bytearray(CMD.pack(0xAA, 0x55, self._cmd_seq & 0xFF,
                                 int(round(v * 1000)), int(round(w * 1000)), 0, 0))
        pkt[-1] = xor8(pkt[:-1])
        self._cmd_seq += 1
        try:
            self.sock.sendto(bytes(pkt), (self.get_parameter('stm_ip').value,
                                          self.get_parameter('cmd_port').value))
        except OSError as e:
            self.get_logger().warn(f'gagal kirim ke STM32: {e}', throttle_duration_sec=5.0)

    def _poll(self):
        for _ in range(64):
            try:
                data, _addr = self.sock.recvfrom(256)
            except (BlockingIOError, OSError):
                return
            p = parse_telem(data)
            if p is None:
                continue
            self._t_last_rx = time.monotonic()
            self._on_packet(p, self.get_clock().now().to_msg())

    def _watchdog(self):
        if time.monotonic() - self._t_last_rx > 2.0:
            self.get_logger().warn('belum ada telemetri dari STM32. Cek kabel LAN, IP laptop 192.168.0.28, '
                                   'ping 192.168.0.50, dan firewall (sudo ufw allow 5001/udp)')

    def _on_packet(self, p, stamp):
        self.get_logger().info(
            f"ENCODER | FL: {p['enc'][0]} | "
            f"RL: {p['enc'][1]} | "
            f"FR: {p['enc'][2]} | "
            f"RR: {p['enc'][3]}",
            throttle_duration_sec=1.0
        )
        
        self._publish_imu(p, stamp)
        self._publish_gps(p, stamp)
        self._publish_odom(p, stamp)

    # ---------------------------------------------------------------- IMU (BNO08x)
    def _publish_imu(self, p, stamp):
        if not (p['flags'] & FLAG_IMU_OK):
            return
        r = p['imu']
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.get_parameter('frame_imu').value
        msg.linear_acceleration.x = r[0] / IMU_ACCEL_LSB_PER_G * G
        msg.linear_acceleration.y = r[1] / IMU_ACCEL_LSB_PER_G * G
        msg.linear_acceleration.z = r[2] / IMU_ACCEL_LSB_PER_G * G
        yaw_sign = self.get_parameter('yaw_sign').value
        msg.angular_velocity.x = math.radians(r[4] / IMU_GYRO_LSB_PER_DPS)
        msg.angular_velocity.y = math.radians(r[5] / IMU_GYRO_LSB_PER_DPS)
        msg.angular_velocity.z = yaw_sign * math.radians(r[6] / IMU_GYRO_LSB_PER_DPS)

        roll = math.radians(p['att'][0] / 100.0)
        pitch = math.radians(p['att'][1] / 100.0)
        yaw = math.radians(yaw_sign * p['att'][2] / 100.0 +
                           self.get_parameter('yaw_offset_deg').value)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        qx, qy, qz, qw = quat_from_rpy(roll, pitch, yaw)
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = qx, qy, qz, qw

        msg.orientation_covariance[0] = 0.1
        msg.orientation_covariance[4] = 0.1
        msg.orientation_covariance[8] = 0.03
        msg.angular_velocity_covariance[0] = 0.02
        msg.angular_velocity_covariance[4] = 0.02
        msg.angular_velocity_covariance[8] = 0.002
        msg.linear_acceleration_covariance[0] = 0.1
        msg.linear_acceleration_covariance[4] = 0.1
        msg.linear_acceleration_covariance[8] = 0.1
        self.pub_imu.publish(msg)

        # Jika STM32 juga mengirim yaw Rotation Vector (0x05 / magnetometer) di imu[3]
        if p['flags2'] & FLAG2_MAG_OK:
            mag_sign = self.get_parameter('mag_yaw_sign').value
            mag_off = self.get_parameter('mag_yaw_offset_deg').value
            yaw_mag = math.radians(mag_sign * (r[3] / 100.0) + mag_off)
            yaw_mag = math.atan2(math.sin(yaw_mag), math.cos(yaw_mag))

            mag_msg = Imu()
            mag_msg.header = msg.header
            mag_msg.linear_acceleration = msg.linear_acceleration
            mag_msg.angular_velocity = msg.angular_velocity
            mag_msg.angular_velocity.z = mag_sign * math.radians(r[6] / IMU_GYRO_LSB_PER_DPS)
            mqx, mqy, mqz, mqw = quat_from_rpy(roll, pitch, yaw_mag)
            mag_msg.orientation.x = mqx
            mag_msg.orientation.y = mqy
            mag_msg.orientation.z = mqz
            mag_msg.orientation.w = mqw
            mag_msg.orientation_covariance = msg.orientation_covariance
            mag_msg.angular_velocity_covariance = msg.angular_velocity_covariance
            mag_msg.linear_acceleration_covariance = msg.linear_acceleration_covariance
            self.pub_imu_mag.publish(mag_msg)

            h_mag = Float32()
            h_mag.data = float((90.0 - math.degrees(yaw_mag)) % 360.0)
            self.pub_heading_mag.publish(h_mag)

    # ---------------------------------------------------------------- GPS (lat, lon, HDOP, satelit)
    def _publish_gps(self, p, stamp):
        # STM32 kirim 10 Hz, GPS 5 Hz: publish hanya kalau gps_seq berubah (ada data GPS baru)
        if p['gps_seq'] == self._last_gps_seq:
            return
        self._last_gps_seq = p['gps_seq']

        hdop = p['hdop100'] / 100.0 if p['hdop100'] > 0 else None

        # Tetap publish jumlah satelit & HDOP meskipun belum 3D fix agar sinyal drop terekam
        sat_msg = Int32()
        sat_msg.data = int(p['nsv'])
        self.pub_sat.publish(sat_msg)

        if hdop is not None:
            h = Float32()
            h.data = float(hdop)
            self.pub_hdop.publish(h)

        if not (p['flags2'] & FLAG2_GPS_OK):          # belum fix 3D -> tidak publish /gps/fix
            return
        hacc = p['hacc_dm'] / 10.0

        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = self.get_parameter('frame_gps').value
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = p['lat_e7'] / 1e7
        msg.longitude = p['lon_e7'] / 1e7
        msg.altitude = 0.0
        var = gps_pos_var(hdop, hacc, self.get_parameter('pos_var').value)
        msg.position_covariance = [var, 0.0, 0.0,
                                   0.0, var, 0.0,
                                   0.0, 0.0, 0.0]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub_gps.publish(msg)

    # ---------------------------------------------------------------- odometry roda
    def _publish_odom(self, p, stamp):
        radius = self.get_parameter('wheel_radius').value
        track = self.get_parameter('track_width').value
        if radius <= 0.0 or track <= 0.0:
            self.get_logger().warn('wheel_radius / track_width belum diisi, /odom_roda tidak dipublish',
                                   throttle_duration_sec=10.0)
            return
        odom_scale = self.get_parameter('odom_scale').value
        res = self.odom.update(p['enc'], p['tick_ms'], radius * odom_scale, track, self.get_parameter('enc_cpr').value)
        if res is None:
            return
        v, w = res
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.get_parameter('frame_odom').value
        msg.child_frame_id = self.get_parameter('frame_base').value
        msg.pose.pose.position.x = self.odom.x
        msg.pose.pose.position.y = self.odom.y
        msg.pose.pose.orientation.z = math.sin(self.odom.th / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.odom.th / 2.0)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        pc = [0.0] * 36
        pc[0] = pc[7] = 0.05
        pc[14] = pc[21] = pc[28] = 1e6
        pc[35] = 0.1
        msg.pose.covariance = pc
        tc = [0.0] * 36
        tc[0] = 0.05
        tc[7] = 1e-3                    # robot diferensial tidak bergerak menyamping
        tc[14] = tc[21] = tc[28] = 1e6
        tc[35] = 0.5
        msg.twist.covariance = tc
        self.pub_odom.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Stm32Publisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()