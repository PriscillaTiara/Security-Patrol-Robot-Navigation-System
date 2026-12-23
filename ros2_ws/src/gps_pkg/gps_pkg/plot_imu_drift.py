#!/usr/bin/env python3
"""
plot_imu_drift.py
Membuat grafik perbandingan:
1. Pure Gyro Integration (memperlihatkan drift akumulasi gyro)
2. Raw Compass Heading (memperlihatkan noise/fluktuasi kompas)
3. EKF Filtered Yaw (membuktikan EKF berhasil meredam noise kompas DAN menahan drift gyro!)

Cara pakai:
    source /opt/ros/humble/setup.bash
    cd ~/gps_ws/src/gps_pkg/gps_pkg
    python3 plot_imu_drift.py <folder_rosbag>

Output:
    hasil_imu_drift.png -> Grafik perbandingan resolusi tinggi siap pakai untuk PPT / Laporan TA
"""

import os
import sys
import math
import numpy as np

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float64

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def quat_to_yaw_deg(q):
    """Mengonversi orientasi quaternion ke sudut yaw dalam derajat (0 - 360)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return math.degrees(yaw)


def unwrap_deg(angles):
    """Menghilangkan lonjakan 360 -> 0 agar grafik terlihat kontinu dan drift terlihat jelas."""
    rad = np.unwrap(np.radians(angles))
    return np.degrees(rad)


def baca_bag_imu(path_bag):
    files = os.listdir(path_bag)
    storage = "mcap" if any(f.endswith(".mcap") for f in files) else "sqlite3"

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path_bag, storage_id=storage),
        rosbag2_py.ConverterOptions("", ""),
    )

    topics_to_read = [
        "/imu/data_raw",
        "/odometry/filtered",
        "/compass/heading_cf",
        "/compass/heading"
    ]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics_to_read))

    t_imu = []
    omega_z = []
    yaw_compass = []

    t_ekf = []
    yaw_ekf = []

    t0 = None

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if t0 is None:
            t0 = stamp

        t_sec = (stamp - t0) * 1e-9

        if topic == "/imu/data_raw":
            msg = deserialize_message(data, Imu)
            t_imu.append(t_sec)
            omega_z.append(msg.angular_velocity.z)
            # Ambil orientasi kompas dari quaternion jika ada
            yaw_comp = quat_to_yaw_deg(msg.orientation)
            yaw_compass.append(yaw_comp)

        elif topic == "/odometry/filtered":
            msg = deserialize_message(data, Odometry)
            t_ekf.append(t_sec)
            yaw_ekf.append(quat_to_yaw_deg(msg.pose.pose.orientation))

        elif topic in ["/compass/heading_cf", "/compass/heading"] and not yaw_compass:
            # Fallback jika heading terpisah
            msg = deserialize_message(data, Float64 if "cf" in topic else Float32)
            t_imu.append(t_sec)
            yaw_compass.append(msg.data)
            omega_z.append(0.0)

    return (np.array(t_imu), np.array(omega_z), np.array(yaw_compass),
            np.array(t_ekf), np.array(yaw_ekf))


def main():
    if len(sys.argv) < 2:
        print("Penggunaan: python3 plot_imu_drift.py <folder_rosbag>")
        sys.exit(1)

    path_bag = os.path.expanduser(sys.argv[1])
    if not os.path.isdir(path_bag):
        print(f"Error: Folder bag tidak ditemukan: {path_bag}")
        sys.exit(1)

    print(f"Membaca data bag dari: {path_bag} ...")
    t_imu, omega_z, compass_raw, t_ekf, ekf_raw = baca_bag_imu(path_bag)

    if len(t_imu) == 0:
        print("Tidak ada data /imu/data_raw ditemukan di dalam bag.")
        sys.exit(1)

    print(f"Total data IMU: {len(t_imu)} titik | Data EKF: {len(t_ekf)} titik")

    # 1. Hitung Pure Gyro Integration: theta_gyro(t) = theta_0 + integral(omega_z * dt)
    # Ini memperlihatkan akumulasi drift gyro jika tidak difusi oleh EKF!
    dt = np.diff(t_imu, prepend=t_imu[0])
    dt[dt > 1.0] = 0.0  # cegah lonjakan jika ada jeda
    dt[dt < 0.0] = 0.0

    # Inisialisasi awal gyro disamakan dengan kompas pertama
    init_yaw = compass_raw[0] if len(compass_raw) > 0 else 0.0
    gyro_integrated_rad = math.radians(init_yaw) + np.cumsum(omega_z * dt)
    gyro_integrated_deg = np.degrees(gyro_integrated_rad)

    # 2. Unwrap angles agar transisi sudut halus
    compass_unwrapped = unwrap_deg(compass_raw) if len(compass_raw) > 0 else np.array([])
    ekf_unwrapped = unwrap_deg(ekf_raw) if len(ekf_raw) > 0 else np.array([])

    # 3. Plotting
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7), sharex=True,
                                   gridspec_kw={'height_ratios': [2.2, 1]})

    # --- SUBPLOT 1: Sudut Heading (Yaw) ---
    ax1.plot(t_imu, gyro_integrated_deg, color="#e65100", linestyle="--", linewidth=1.8,
             label="Pure Gyro Integration (Akumulasi Drift)")
    
    if len(compass_unwrapped) > 0:
        ax1.plot(t_imu, compass_unwrapped, color="#0288d1", alpha=0.45, linewidth=1.2,
                 label="Raw Compass / Magnetometer")

    if len(ekf_unwrapped) > 0:
        ax1.plot(t_ekf, ekf_unwrapped, color="#2e7d32", linewidth=2.4,
                 label="EKF Filtered Heading")

    ax1.set_ylabel("Heading / Yaw Angle (Derajat)", fontsize=11, fontweight="bold")
    ax1.set_title("IMU | Compass | EKF filtered plotting from ros2 bag",
                  fontsize=13, fontweight="bold", pad=12)
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper left", fontsize=10, framealpha=0.9)

    # --- SUBPLOT 2: Kecepatan Sudut Gyroscope Z ---
    ax2.plot(t_imu, np.degrees(omega_z), color="#546e7a", linewidth=1.0,
             label="Gyroscope Z Rate (deg/s)")
    ax2.axhline(0, color="black", linestyle="--", alpha=0.4, linewidth=0.8)
    ax2.set_xlabel("Waktu (Detik)", fontsize=11, fontweight="bold")
    ax2.set_ylabel("Laju Putar (deg/s)", fontsize=10, fontweight="bold")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper right", fontsize=9)

    plt.tight_layout()

    out_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil_imu_drift.png")
    plt.savefig(out_file, dpi=200, bbox_inches="tight")
    print(f"\n✅ Grafik berhasil disimpan ke: {out_file}")
    print("Grafik ini siap kamu masukkan ke Slide PPT atau Laporan TA!")


if __name__ == "__main__":
    main()
