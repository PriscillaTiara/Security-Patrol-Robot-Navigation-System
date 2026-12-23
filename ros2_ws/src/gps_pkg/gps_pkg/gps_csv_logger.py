#!/usr/bin/env python3
"""
gps_csv_logger.py - Node Live CSV & Offline Analisis/Grafik Rosbag GPS + EKF
=============================================================================
1. Mode Live (ROS 2 node terpisah saat patroli):
   ros2 run gps_pkg gps_csv_logger
   ros2 run gps_pkg gps_csv_logger --ros-args -p output_csv:=/path/ke/log.csv

2. Mode Offline (ekspor CSV + semua grafik & ringkasan metrik dari ros2 bag):
   ros2 run gps_pkg gps_csv_logger ~/gps_ws/lurus_20m2
   python3 ~/gps_ws/src/gps_pkg/gps_pkg/gps_csv_logger.py ~/gps_ws/lurus_20m2
   python3 ~/gps_ws/src/gps_pkg/gps_pkg/gps_csv_logger.py ~/gps_ws/lurus_20m2 --no-plots
"""

import argparse
import csv
import math
import os
import sqlite3
import struct
import sys
from datetime import datetime

import numpy as np

CSV_HEADER = [
    "timestamp_s",
    "elapsed_s",
    "lat",
    "lon",
    "ekf_lat",
    "ekf_lon",
    "satellites",
    "hdop",
    "pos_cov_m2",
    "fix_status",
]

DEFAULT_LOG_DIR = os.path.expanduser("~/gps_ws/logs")


def _fmt_float(val, precision=7):
    return f"{val:.{precision}f}" if val is not None else ""


def _build_row(t_sec, t0_sec, lat, lon, ekf_lat, ekf_lon, sat, hdop, pos_cov, fix_status):
    elapsed = (t_sec - t0_sec) if (t0_sec is not None) else 0.0
    return [
        f"{t_sec:.3f}",
        f"{elapsed:.3f}",
        _fmt_float(lat, 7),
        _fmt_float(lon, 7),
        _fmt_float(ekf_lat, 7),
        _fmt_float(ekf_lon, 7),
        str(sat) if sat is not None else "",
        _fmt_float(hdop, 2),
        _fmt_float(pos_cov, 2),
        str(fix_status) if fix_status is not None else "",
    ]


# ---------------------------------------------------------------------------
# Live ROS 2 Node (dipertahankan untuk logging real-time saat patroli)
# ---------------------------------------------------------------------------
def _run_live_node(out_csv):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import Float32, Int32

    class GpsCsvLoggerNode(Node):
        """ROS 2 node terpisah untuk mencatat topik GPS ke CSV secara real-time."""

        def __init__(self, out_csv_path=None):
            super().__init__("gps_csv_logger")

            default_name = f"gps_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            default_path = os.path.join(DEFAULT_LOG_DIR, default_name)
            self.declare_parameter("output_csv", out_csv_path or default_path)
            self.out_path = os.path.expanduser(self.get_parameter("output_csv").value)

            os.makedirs(os.path.dirname(os.path.abspath(self.out_path)), exist_ok=True)
            self._file = open(self.out_path, "w", newline="")
            self._writer = csv.writer(self._file)
            self._writer.writerow(CSV_HEADER)
            self._file.flush()

            self._t0 = None
            self._sat = None
            self._hdop = None
            self._ekf_lat = None
            self._ekf_lon = None
            self._rows = 0
            self._last_fix_time = None

            self.create_subscription(NavSatFix, "/gps/fix", self._cb_fix, 20)
            self.create_subscription(NavSatFix, "/gps/filtered", self._cb_ekf, 20)
            self.create_subscription(Float32, "/gps/hdop", self._cb_hdop, 20)
            self.create_subscription(Int32, "/gps/satellites", self._cb_sat, 20)

            self.get_logger().info(f"Logging GPS ke: {self.out_path}")

        def _stamp_sec(self, stamp_msg=None):
            if stamp_msg is not None and (stamp_msg.sec > 0 or stamp_msg.nanosec > 0):
                return stamp_msg.sec + stamp_msg.nanosec * 1e-9
            return self.get_clock().now().nanoseconds * 1e-9

        def _write_row(self, t_sec, lat, lon, pos_cov, fix_status):
            if self._t0 is None:
                self._t0 = t_sec
            row = _build_row(
                t_sec, self._t0,
                lat, lon,
                self._ekf_lat, self._ekf_lon,
                self._sat, self._hdop,
                pos_cov, fix_status,
            )
            self._writer.writerow(row)
            self._file.flush()
            self._rows += 1

        def _cb_ekf(self, msg: NavSatFix):
            if msg.latitude != 0.0:
                self._ekf_lat = msg.latitude
                self._ekf_lon = msg.longitude

        def _cb_hdop(self, msg: Float32):
            self._hdop = float(msg.data)

        def _cb_sat(self, msg: Int32):
            self._sat = int(msg.data)
            now = self.get_clock().now().nanoseconds * 1e-9
            if self._last_fix_time is None or (now - self._last_fix_time) > 1.5:
                self._write_row(now, None, None, None, -1)

        def _cb_fix(self, msg: NavSatFix):
            t_sec = self._stamp_sec(msg.header.stamp)
            self._last_fix_time = self.get_clock().now().nanoseconds * 1e-9
            cov = msg.position_covariance[0] if msg.position_covariance[0] > 0.0 else None
            self._write_row(t_sec, msg.latitude, msg.longitude, cov, msg.status.status)

            if self._rows % 10 == 0:
                self.get_logger().info(
                    f"Rows={self._rows} | Sat={self._sat} | HDOP={self._hdop} | "
                    f"Lat={msg.latitude:.6f}, Lon={msg.longitude:.6f}"
                )

        def close(self):
            if self._file and not self._file.closed:
                self._file.flush()
                self._file.close()

    rclpy.init()
    node = GpsCsvLoggerNode(out_csv_path=out_csv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ---------------------------------------------------------------------------
# Pembaca Rosbag2 (rosbag2_py jika tersedia, fallback ke SQLite+CDR langsung)
# ---------------------------------------------------------------------------
def _align(off, n):
    return 4 + ((off - 4 + n - 1) & ~(n - 1))


def _cdr_header(buf, off=4):
    off = _align(off, 4) + 8
    strlen = struct.unpack_from("<I", buf, off)[0]
    return off + 4 + strlen


def _cdr_navsatfix(buf):
    off = _cdr_header(buf, 4)
    status = struct.unpack_from("<b", buf, off)[0]
    off = _align(_align(off + 1, 2) + 2, 8)
    lat, lon, _ = struct.unpack_from("<3d", buf, off)
    cov = struct.unpack_from("<9d", buf, off + 24)
    return status, lat, lon, cov[0]


def _cdr_imu(buf):
    off = _align(_cdr_header(buf, 4), 8)
    qx, qy, qz, qw = struct.unpack_from("<4d", buf, off)
    _, _, gz = struct.unpack_from("<3d", buf, off + 104)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return yaw, gz


def _cdr_odom(buf):
    off = _align(_cdr_header(buf, 4), 4)
    strlen = struct.unpack_from("<I", buf, off)[0]
    off = _align(off + 4 + strlen, 8)
    px, py, _ = struct.unpack_from("<3d", buf, off)
    qx, qy, qz, qw = struct.unpack_from("<4d", buf, off + 24)
    vx, _, _ = struct.unpack_from("<3d", buf, off + 24 + 32 + 288)
    wz = struct.unpack_from("<3d", buf, off + 24 + 32 + 288 + 24)[2]
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return px, py, yaw, vx, wz


def _iter_bag_messages(bag_path):
    """Yield (topic, t_sec, parsed_dict) dari folder ros2 bag."""
    files = os.listdir(bag_path)
    db_files = sorted(f for f in files if f.endswith(".db3"))
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import NavSatFix, Imu
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Float32, Float64, Int32

        storage = "mcap" if any(f.endswith(".mcap") for f in files) else "sqlite3"
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage),
            rosbag2_py.ConverterOptions("", ""),
        )
        topics = [
            "/gps/fix", "/gps/filtered", "/gps/hdop", "/gps/satellites",
            "/imu/data_raw", "/odom_roda", "/odometry/filtered", "/ekf/heading",
        ]
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            t_sec = stamp * 1e-9
            if topic in ("/gps/fix", "/gps/filtered"):
                m = deserialize_message(data, NavSatFix)
                yield topic, t_sec, (m.status.status, m.latitude, m.longitude, m.position_covariance[0])
            elif topic == "/gps/hdop":
                yield topic, t_sec, float(deserialize_message(data, Float32).data)
            elif topic == "/gps/satellites":
                yield topic, t_sec, int(deserialize_message(data, Int32).data)
            elif topic == "/ekf/heading":
                yield topic, t_sec, float(deserialize_message(data, Float64).data)
            elif topic == "/imu/data_raw":
                m = deserialize_message(data, Imu)
                q = m.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                yield topic, t_sec, (yaw, m.angular_velocity.z)
            elif topic in ("/odom_roda", "/odometry/filtered"):
                m = deserialize_message(data, Odometry)
                q = m.pose.pose.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                yield topic, t_sec, (
                    m.pose.pose.position.x, m.pose.pose.position.y,
                    yaw, m.twist.twist.linear.x, m.twist.twist.angular.z,
                )
        return
    except ImportError:
        pass

    if not db_files:
        raise RuntimeError("rosbag2_py tidak tersedia dan tidak ada file .db3 di folder bag.")

    conn = sqlite3.connect(os.path.join(bag_path, db_files[0]))
    topics = dict(conn.execute("SELECT id, name FROM topics").fetchall())
    for tid, ts, data in conn.execute("SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp"):
        topic = topics.get(tid, "")
        t_sec = ts * 1e-9
        if topic in ("/gps/fix", "/gps/filtered"):
            yield topic, t_sec, _cdr_navsatfix(data)
        elif topic == "/gps/hdop":
            yield topic, t_sec, float(struct.unpack_from("<f", data, 4)[0])
        elif topic == "/gps/satellites":
            yield topic, t_sec, int(struct.unpack_from("<i", data, 4)[0])
        elif topic == "/ekf/heading":
            yield topic, t_sec, float(struct.unpack_from("<d", data, 4)[0])
        elif topic == "/imu/data_raw":
            yield topic, t_sec, _cdr_imu(data)
        elif topic in ("/odom_roda", "/odometry/filtered"):
            yield topic, t_sec, _cdr_odom(data)
    conn.close()


# ---------------------------------------------------------------------------
# Ekspor CSV + Analisis & Grafik Lengkap
# ---------------------------------------------------------------------------
def _to_meters(points, lat0, lon0):
    xs = [(lon - lon0) * 111320.0 * math.cos(math.radians(lat0)) for _, lon in points]
    ys = [(lat - lat0) * 110574.0 for lat, _ in points]
    return np.column_stack([xs, ys]) if points else np.zeros((0, 2))


def export_bag_to_csv(bag_path: str, out_csv: str = None, make_plots: bool = True, out_dir: str = None, start_s: float = 0.0, end_s: float = None) -> str:
    """Membaca folder ros2 bag, mengekspor CSV, serta membuat grafik & ringkasan metrik."""
    bag_path = os.path.abspath(os.path.expanduser(bag_path))
    if not os.path.isdir(bag_path):
        raise FileNotFoundError(f"Folder rosbag tidak ditemukan: {bag_path}")

    bag_name = os.path.basename(bag_path)
    if out_dir:
        report_dir = os.path.abspath(os.path.expanduser(out_dir))
    else:
        report_dir = os.path.join(DEFAULT_LOG_DIR, bag_name)
    os.makedirs(report_dir, exist_ok=True)

    if not out_csv:
        out_csv = os.path.join(report_dir, f"{bag_name}_gps_log.csv")
    else:
        out_csv = os.path.expanduser(out_csv)
        parent = os.path.dirname(os.path.abspath(out_csv))
        if parent:
            os.makedirs(parent, exist_ok=True)

    t0 = None
    sat = None
    hdop = None
    ekf_lat = None
    ekf_lon = None
    last_fix_t = None
    rows = 0

    gps_raw = []      # (t_rel, lat, lon, cov)
    gps_filt = []     # (t_rel, lat, lon)
    hdop_ts = []      # (t_rel, hdop)
    sat_ts = []       # (t_rel, sat)
    imu_ts = []       # (t_rel, yaw_rad, gz)
    odom_roda = []    # (t_rel, px, py, yaw, vx, wz)
    odom_filt = []    # (t_rel, px, py, yaw, vx, wz)
    ekf_hdg_ts = []   # (t_rel, deg)

    with open(out_csv, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)

        for topic, t_sec, val in _iter_bag_messages(bag_path):
            if t0 is None:
                t0 = t_sec
            t_rel = t_sec - t0
            if t_rel < start_s:
                continue
            if end_s is not None and t_rel > end_s:
                continue
            t_rel_plot = t_rel - start_s

            if topic == "/gps/filtered":
                st, lat, lon, _ = val
                if lat != 0.0 and st >= 0:
                    ekf_lat, ekf_lon = lat, lon
                    gps_filt.append((t_rel_plot, lat, lon))
            elif topic == "/gps/hdop":
                hdop = val
                hdop_ts.append((t_rel_plot, val))
            elif topic == "/gps/satellites":
                sat = val
                sat_ts.append((t_rel_plot, val))
                if last_fix_t is None or (t_sec - last_fix_t) > 1.5:
                    writer.writerow(_build_row(t_sec, t0 + start_s, None, None, ekf_lat, ekf_lon, sat, hdop, None, -1))
                    rows += 1
            elif topic == "/gps/fix":
                st, lat, lon, cov = val
                last_fix_t = t_sec
                cov_out = cov if cov > 0.0 else None
                writer.writerow(_build_row(t_sec, t0 + start_s, lat, lon, ekf_lat, ekf_lon, sat, hdop, cov_out, st))
                rows += 1
                if lat != 0.0 and st >= 0:
                    gps_raw.append((t_rel_plot, lat, lon, cov))
            elif topic == "/imu/data_raw":
                imu_ts.append((t_rel_plot, val[0], val[1]))
            elif topic == "/odom_roda":
                odom_roda.append((t_rel_plot, *val))
            elif topic == "/odometry/filtered":
                odom_filt.append((t_rel_plot, *val))
            elif topic == "/ekf/heading":
                ekf_hdg_ts.append((t_rel_plot, val))

    print(f"[OK] CSV tersimpan ({rows} baris): {out_csv}")

    if make_plots and gps_raw:
        _generate_analysis_and_plots(
            bag_name=bag_name,
            report_dir=report_dir,
            gps_raw=gps_raw,
            gps_filt=gps_filt,
            hdop_ts=hdop_ts,
            sat_ts=sat_ts,
            imu_ts=imu_ts,
            odom_roda=odom_roda,
            odom_filt=odom_filt,
            ekf_hdg_ts=ekf_hdg_ts,
        )
    return out_csv


def _generate_analysis_and_plots(
    bag_name, report_dir, gps_raw, gps_filt, hdop_ts, sat_ts, imu_ts, odom_roda, odom_filt, ekf_hdg_ts
):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lat0, lon0 = gps_raw[0][1], gps_raw[0][2]
    t_raw = np.array([g[0] for g in gps_raw])
    raw_xy = _to_meters([(g[1], g[2]) for g in gps_raw], lat0, lon0)
    cov_raw = np.array([g[3] for g in gps_raw])

    t_flt = np.array([g[0] for g in gps_filt])
    flt_xy = _to_meters([(g[1], g[2]) for g in gps_filt], lat0, lon0)

    # Hitung metrik jarak
    raw_path_dist = float(np.sum(np.hypot(np.diff(raw_xy[:, 0]), np.diff(raw_xy[:, 1])))) if len(raw_xy) > 1 else 0.0
    raw_disp = float(math.hypot(raw_xy[-1, 0] - raw_xy[0, 0], raw_xy[-1, 1] - raw_xy[0, 1])) if len(raw_xy) > 1 else 0.0

    flt_path_dist = float(np.sum(np.hypot(np.diff(flt_xy[:, 0]), np.diff(flt_xy[:, 1])))) if len(flt_xy) > 1 else 0.0
    flt_disp = float(math.hypot(flt_xy[-1, 0] - flt_xy[0, 0], flt_xy[-1, 1] - flt_xy[0, 1])) if len(flt_xy) > 1 else 0.0

    od_arr = np.array(odom_roda) if odom_roda else np.zeros((0, 6))
    ef_arr = np.array(odom_filt) if odom_filt else np.zeros((0, 6))
    im_arr = np.array(imu_ts) if imu_ts else np.zeros((0, 3))

    od_int_dist = float(np.sum(np.abs(od_arr[:-1, 4]) * np.diff(od_arr[:, 0]))) if len(od_arr) > 1 else 0.0
    od_disp = float(math.hypot(od_arr[-1, 1] - od_arr[0, 1], od_arr[-1, 2] - od_arr[0, 2])) if len(od_arr) > 1 else 0.0
    ef_path_dist = float(np.sum(np.hypot(np.diff(ef_arr[:, 1]), np.diff(ef_arr[:, 2])))) if len(ef_arr) > 1 else 0.0
    ef_disp = float(math.hypot(ef_arr[-1, 1] - ef_arr[0, 1], ef_arr[-1, 2] - ef_arr[0, 2])) if len(ef_arr) > 1 else 0.0

    # Raw vs EKF error (disamakan waktu terdekat)
    err = np.zeros(0)
    along = np.zeros(0)
    cross = np.zeros(0)
    if len(flt_xy) > 0:
        idx_f = np.clip(np.searchsorted(t_flt, t_raw), 0, len(t_flt) - 1)
        dx_e = flt_xy[idx_f, 0] - raw_xy[:, 0]
        dy_e = flt_xy[idx_f, 1] - raw_xy[:, 1]
        err = np.hypot(dx_e, dy_e)
        if len(ef_arr) > 0:
            idx_e = np.clip(np.searchsorted(ef_arr[:, 0], t_raw), 0, len(ef_arr) - 1)
            th = ef_arr[idx_e, 3]
            along = dx_e * np.cos(th) + dy_e * np.sin(th)
            cross = -dx_e * np.sin(th) + dy_e * np.cos(th)

    # Scatter / CEP sekitar centroid (berguna untuk uji diam maupun sebaran)
    raw_cep50 = float(np.median(np.hypot(raw_xy[:, 0] - raw_xy[:, 0].mean(), raw_xy[:, 1] - raw_xy[:, 1].mean())))
    raw_cep95 = float(np.percentile(np.hypot(raw_xy[:, 0] - raw_xy[:, 0].mean(), raw_xy[:, 1] - raw_xy[:, 1].mean()), 95))
    flt_cep50 = float(np.median(np.hypot(flt_xy[:, 0] - flt_xy[:, 0].mean(), flt_xy[:, 1] - flt_xy[:, 1].mean()))) if len(flt_xy) else 0.0
    flt_cep95 = float(np.percentile(np.hypot(flt_xy[:, 0] - flt_xy[:, 0].mean(), flt_xy[:, 1] - flt_xy[:, 1].mean()), 95)) if len(flt_xy) else 0.0

    # Cross-track terhadap garis lurus Start -> Finish (dari EKF)
    line_dev_raw = np.zeros(0)
    line_dev_flt = np.zeros(0)
    if len(flt_xy) > 2 and flt_disp > 1.0:
        ux = (flt_xy[-1, 0] - flt_xy[0, 0]) / flt_disp
        uy = (flt_xy[-1, 1] - flt_xy[0, 1]) / flt_disp
        line_dev_raw = -(raw_xy[:, 0] - flt_xy[0, 0]) * uy + (raw_xy[:, 1] - flt_xy[0, 1]) * ux
        line_dev_flt = -(flt_xy[:, 0] - flt_xy[0, 0]) * uy + (flt_xy[:, 1] - flt_xy[0, 1]) * ux

    # Smoothness (RMS percepatan)
    def _accel_rms(xy, t):
        if len(xy) < 5:
            return 0.0
        dt = np.median(np.diff(t))
        if dt <= 0:
            return 0.0
        ddx = np.diff(xy[:, 0], 2) / (dt ** 2)
        ddy = np.diff(xy[:, 1], 2) / (dt ** 2)
        return float(np.sqrt(np.mean(ddx ** 2 + ddy ** 2)))

    raw_acc = _accel_rms(raw_xy, t_raw)
    flt_acc = _accel_rms(flt_xy, t_flt)

    # Ringkasan teks
    dur = max(t_raw[-1], t_flt[-1] if len(t_flt) else 0.0)
    lines = [
        f"=== LAPORAN ANALISIS ROSBAG: {bag_name} ===",
        f"Durasi rekaman          : {dur:.2f} s",
        f"Sampel GPS / EKF / Odom : {len(gps_raw)} / {len(gps_filt)} / {len(odom_roda)}",
        "",
        "[1] JARAK & PERPINDAHAN (meter)",
        f"  Raw GPS  (path / disp): {raw_path_dist:.2f} m / {raw_disp:.2f} m",
        f"  EKF GPS  (path / disp): {flt_path_dist:.2f} m / {flt_disp:.2f} m",
        f"  EKF Odom (path / disp): {ef_path_dist:.2f} m / {ef_disp:.2f} m",
        f"  Odom Roda (int / disp): {od_int_dist:.2f} m / {od_disp:.2f} m",
        "",
        "[2] KUALITAS SINYAL GPS",
    ]
    if sat_ts:
        sv = np.array([s[1] for s in sat_ts])
        lines.append(f"  Satelit (min/med/max) : {sv.min()} / {np.median(sv):.0f} / {sv.max()}")
    if hdop_ts:
        hv = np.array([h[1] for h in hdop_ts])
        lines.append(f"  HDOP    (min/med/max) : {hv.min():.2f} / {np.median(hv):.2f} / {hv.max():.2f}")
    lines.append(f"  pos_cov (min/med/max) : {cov_raw.min():.2f} / {np.median(cov_raw):.2f} / {cov_raw.max():.2f} m^2")

    if len(err) > 0:
        lines += [
            "",
            "[3] DEVIASI EKF vs RAW GPS",
            f"  Error Mean / Median   : {err.mean():.3f} m / {np.median(err):.3f} m",
            f"  Error RMSE / P95 / Max: {np.sqrt(np.mean(err**2)):.3f} m / {np.percentile(err,95):.3f} m / {err.max():.3f} m",
        ]
        if len(along) > 0:
            lines.append(f"  Along-track mean/med  : {along.mean():+.3f} m / {np.median(along):+.3f} m")
            lines.append(f"  Cross-track mean/std  : {cross.mean():+.3f} m / {cross.std():.3f} m")
    if len(line_dev_flt) > 0:
        lines += [
            "",
            "[4] DEVIASI TERHADAP GARIS LURUS START-FINISH",
            f"  Raw GPS RMS / Max     : {np.sqrt(np.mean(line_dev_raw**2)):.3f} m / {np.max(np.abs(line_dev_raw)):.3f} m",
            f"  EKF     RMS / Max     : {np.sqrt(np.mean(line_dev_flt**2)):.3f} m / {np.max(np.abs(line_dev_flt)):.3f} m",
        ]
    lines += [
        "",
        "[5] KEHALUSAN & SEBARAN",
        f"  Smoothness accel RMS  : Raw={raw_acc:.2f} m/s^2 | EKF={flt_acc:.2f} m/s^2",
        f"  Scatter CEP50 / CEP95 : Raw={raw_cep50:.2f}/{raw_cep95:.2f} m | EKF={flt_cep50:.2f}/{flt_cep95:.2f} m",
    ]
    summary_text = "\n".join(lines)
    summary_path = os.path.join(report_dir, "04_summary_metrics.txt")
    with open(summary_path, "w") as f:
        f.write(summary_text + "\n")
    print("\n" + summary_text)

    # --- GRAFIK 1: Trajectory 2D ---
    fig, ax = plt.subplots(figsize=(9, 7))
    ax.scatter(raw_xy[:, 0], raw_xy[:, 1], c="tab:red", s=14, alpha=0.55, label=f"Raw GPS ({raw_path_dist:.1f} m)")
    if len(flt_xy) > 0:
        ax.plot(flt_xy[:, 0], flt_xy[:, 1], "g-", lw=2.2, label=f"EKF Filtered ({flt_path_dist:.1f} m)")
        ax.plot([flt_xy[0, 0], flt_xy[-1, 0]], [flt_xy[0, 1], flt_xy[-1, 1]],
                "k--", lw=1.0, alpha=0.6, label=f"Garis Start-Finish ({flt_disp:.1f} m)")
        ax.scatter([flt_xy[0, 0]], [flt_xy[0, 1]], c="blue", s=90, marker="^", zorder=5, label="Start")
        ax.scatter([flt_xy[-1, 0]], [flt_xy[-1, 1]], c="black", s=90, marker="s", zorder=5, label="Finish")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("Timur / East (m)")
    ax.set_ylabel("Utara / North (m)")
    ax.set_title(f"Trajektori 2D — {bag_name}")
    ax.legend(loc="best", fontsize=9)
    p1 = os.path.join(report_dir, "01_trajectory_2d.png")
    fig.savefig(p1, dpi=150, bbox_inches="tight")
    plt.close(fig)

    # --- GRAFIK 2: Persebaran Error & Histogram ---
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8))
    if len(err) > 0:
        if flt_disp < 3.0:
            # Uji diam: pisahkan titik Raw GPS (merah) vs EKF (hijau) sekitar titik tengah EKF
            cx, cy = flt_xy[:, 0].mean(), flt_xy[:, 1].mean()
            axes[0].scatter(raw_xy[:, 0] - cx, raw_xy[:, 1] - cy,
                            s=14, alpha=0.5, c="tab:red", label=f"Raw GPS (CEP95={raw_cep95:.2f}m)")
            axes[0].scatter(flt_xy[:, 0] - cx, flt_xy[:, 1] - cy,
                            s=14, alpha=0.65, c="tab:green", label=f"EKF (CEP95={flt_cep95:.2f}m)")
            axes[0].set_title("Sebaran Posisi Diam: Raw GPS vs EKF")
            axes[0].set_xlabel("ΔX Timur dari Centroid (m)")
            axes[0].set_ylabel("ΔY Utara dari Centroid (m)")
            axes[0].legend(fontsize=8, loc="best")
        else:
            # Uji gerak: warna berdasarkan waktu (detik) agar terlihat kapan selisih terjadi
            sc = axes[0].scatter(raw_xy[:, 0] - flt_xy[idx_f, 0], raw_xy[:, 1] - flt_xy[idx_f, 1],
                                 s=14, alpha=0.75, c=t_raw, cmap="viridis")
            fig.colorbar(sc, ax=axes[0], label="Waktu (s)")
            axes[0].set_title("Persebaran Selisih (Raw GPS - EKF)")
            axes[0].set_xlabel("ΔX Timur (m)")
            axes[0].set_ylabel("ΔY Utara (m)")
        axes[0].axhline(0, color="k", lw=0.8, alpha=0.5)
        axes[0].axvline(0, color="k", lw=0.8, alpha=0.5)
        axes[0].set_aspect("equal", adjustable="datalim")
        axes[0].grid(True, alpha=0.3)

        axes[1].hist(err, bins=25, color="steelblue", edgecolor="white", alpha=0.85)
        axes[1].axvline(err.mean(), color="red", ls="--", lw=1.5, label=f"Mean={err.mean():.2f}m")
        axes[1].axvline(np.percentile(err, 95), color="orange", ls=":", lw=1.8, label=f"P95={np.percentile(err,95):.2f}m")
        axes[1].set_title("Distribusi Error |Raw GPS - EKF|")
        axes[1].set_xlabel("Jarak Error (m)")
        axes[1].set_ylabel("Frekuensi")
        axes[1].legend(fontsize=8)
        axes[1].grid(True, alpha=0.3)

    if len(line_dev_flt) > 0:
        axes[2].plot(t_raw, line_dev_raw, "r.", ms=4, alpha=0.6, label=f"Raw GPS (RMS={np.sqrt(np.mean(line_dev_raw**2)):.2f}m)")
        axes[2].plot(t_flt, line_dev_flt, "g-", lw=1.8, label=f"EKF (RMS={np.sqrt(np.mean(line_dev_flt**2)):.2f}m)")
        axes[2].axhline(0, color="k", ls="--", lw=0.8)
        axes[2].set_title("Deviasi Menyamping vs Garis Lurus")
        axes[2].set_xlabel("Waktu (s)")
        axes[2].set_ylabel("Deviasi Lateral (m)")
        axes[2].legend(fontsize=8)
        axes[2].grid(True, alpha=0.3)
    elif len(along) > 0:
        axes[2].hist(along, bins=20, alpha=0.6, label="Along-track")
        axes[2].hist(cross, bins=20, alpha=0.6, label="Cross-track")
        axes[2].set_title("Distribusi Along vs Cross-track")
        axes[2].legend(fontsize=8)
        axes[2].grid(True, alpha=0.3)

    fig.suptitle(f"Persebaran & Distribusi Error — {bag_name}", fontsize=12, fontweight="bold")
    p2 = os.path.join(report_dir, "02_scatter_error_distribution.png")
    fig.savefig(p2, dpi=150, bbox_inches="tight")
    plt.close(fig)

    # --- GRAFIK 3: Time-Series Sensor & Kualitas GPS ---
    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    if len(od_arr) > 0:
        axes[0].plot(od_arr[:, 0], od_arr[:, 4], label="Odom Roda vx (m/s)", lw=1.2, alpha=0.85)
    if len(ef_arr) > 0:
        axes[0].plot(ef_arr[:, 0], ef_arr[:, 4], label="EKF vx (m/s)", lw=1.5, ls="--")
    if len(t_raw) > 2:
        dt_g = np.maximum(np.diff(t_raw), 1e-3)
        v_g = np.hypot(np.diff(raw_xy[:, 0]), np.diff(raw_xy[:, 1])) / dt_g
        axes[0].plot(t_raw[1:], v_g, "r.", ms=3, alpha=0.45, label="GPS speed (m/s)")
    axes[0].set_ylabel("Kecepatan (m/s)")
    axes[0].set_title(f"Time-Series Sensor & EKF — {bag_name}")
    axes[0].legend(loc="upper right", fontsize=8)
    axes[0].grid(True, alpha=0.3)

    if len(im_arr) > 0:
        axes[1].plot(im_arr[:, 0], np.degrees(im_arr[:, 1]), label="IMU Yaw (deg)", lw=1.1, alpha=0.8)
    if len(ef_arr) > 0:
        axes[1].plot(ef_arr[:, 0], np.degrees(ef_arr[:, 3]), label="EKF Yaw (deg)", lw=1.5)
    axes[1].set_ylabel("Yaw ENU (deg)")
    axes[1].legend(loc="upper right", fontsize=8)
    axes[1].grid(True, alpha=0.3)

    if sat_ts:
        st_arr = np.array(sat_ts)
        axes[2].plot(st_arr[:, 0], st_arr[:, 1], "b-", lw=1.2, label="Satelit")
    axes[2].set_ylabel("Satelit", color="b")
    if hdop_ts:
        ax2_r = axes[2].twinx()
        hd_arr = np.array(hdop_ts)
        ax2_r.plot(hd_arr[:, 0], hd_arr[:, 1], "m-", lw=1.2, label="HDOP")
        ax2_r.set_ylabel("HDOP", color="m")
    axes[2].grid(True, alpha=0.3)

    axes[3].plot(t_raw, cov_raw, "tab:orange", lw=1.2, label="pos_cov (m^2)")
    if len(err) > 0:
        ax3_r = axes[3].twinx()
        ax3_r.plot(t_raw, err, "tab:red", lw=1.0, alpha=0.75, label="|GPS - EKF| (m)")
        ax3_r.set_ylabel("Error (m)", color="tab:red")
    axes[3].set_ylabel("pos_cov (m^2)", color="tab:orange")
    axes[3].set_xlabel("Waktu (detik)")
    axes[3].grid(True, alpha=0.3)

    p3 = os.path.join(report_dir, "03_sensor_timeseries.png")
    fig.savefig(p3, dpi=150, bbox_inches="tight")
    plt.close(fig)

    _generate_html_map(
        bag_name=bag_name,
        report_dir=report_dir,
        gps_raw=gps_raw,
        gps_filt=gps_filt,
        raw_path_dist=raw_path_dist,
        flt_path_dist=flt_path_dist,
        flt_disp=flt_disp,
    )

    print(f"[OK] Grafik & peta tersimpan di: {report_dir}")


def _generate_html_map(bag_name, report_dir, gps_raw, gps_filt, raw_path_dist, flt_path_dist, flt_disp):
    """Membuat peta satelit interaktif (Leaflet) dengan titik Raw GPS + garis Path EKF."""
    import json

    raw_pts = [
        {"lat": round(g[1], 7), "lon": round(g[2], 7), "t": round(g[0], 1), "cov": round(g[3], 2)}
        for g in gps_raw
    ]
    # Downsample ringan EKF hanya jika sangat banyak agar browser tetap ringan, tetap presisi
    step = max(1, len(gps_filt) // 4000)
    ekf_pts = [[round(g[1], 7), round(g[2], 7)] for g in gps_filt[::step]]
    if gps_filt and ekf_pts[-1] != [round(gps_filt[-1][1], 7), round(gps_filt[-1][2], 7)]:
        ekf_pts.append([round(gps_filt[-1][1], 7), round(gps_filt[-1][2], 7)])

    center_lat = gps_raw[0][1]
    center_lon = gps_raw[0][2]

    html = f"""<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8"/>
  <title>Peta Trajektori — {bag_name}</title>
  <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
  <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
  <style>
    html, body {{ margin: 0; height: 100%; font-family: sans-serif; }}
    #map {{ height: 100%; width: 100%; }}
    .info-box {{
      background: rgba(255, 255, 255, 0.92);
      padding: 10px 14px;
      border-radius: 8px;
      box-shadow: 0 2px 8px rgba(0,0,0,0.25);
      font-size: 13px;
      line-height: 1.5;
    }}
    .dot {{ display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 6px; }}
    .line {{ display: inline-block; width: 16px; height: 3px; vertical-align: middle; margin-right: 6px; }}
  </style>
</head>
<body>
<div id="map"></div>
<script>
  const rawPts = {json.dumps(raw_pts)};
  const ekfPts = {json.dumps(ekf_pts)};

  const googleSat = L.tileLayer('https://mt1.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}', {{
    maxZoom: 22, maxNativeZoom: 20, attribution: 'Google Satellite Hybrid'
  }});
  const esriSat = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{{z}}/{{y}}/{{x}}', {{
    maxZoom: 22, maxNativeZoom: 19, attribution: 'Esri World Imagery'
  }});
  const osm = L.tileLayer('https://{{s}}.tile.openstreetmap.org/{{z}}/{{x}}/{{y}}.png', {{
    maxZoom: 22, maxNativeZoom: 19, attribution: 'OpenStreetMap'
  }});

  const map = L.map('map', {{
    center: [{center_lat}, {center_lon}],
    zoom: 20,
    layers: [googleSat]
  }});

  const rawLayer = L.layerGroup();
  rawPts.forEach((p, idx) => {{
    L.circleMarker([p.lat, p.lon], {{
      radius: 3.5,
      color: '#b91c1c',
      weight: 1,
      fillColor: '#ef4444',
      fillOpacity: 0.85
    }}).bindPopup(`Raw GPS #${{idx+1}}<br>t = ${{p.t}} s<br>cov = ${{p.cov}} m²<br>${{p.lat}}, ${{p.lon}}`)
      .addTo(rawLayer);
  }});
  rawLayer.addTo(map);

  const ekfLayer = L.layerGroup();
  if (ekfPts.length > 0) {{
    L.polyline(ekfPts, {{ color: '#22c55e', weight: 4, opacity: 0.95 }}).addTo(ekfLayer);
    L.circleMarker(ekfPts[0], {{
      radius: 6, color: '#1d4ed8', fillColor: '#3b82f6', fillOpacity: 1
    }}).bindPopup('Start EKF').addTo(ekfLayer);
    L.circleMarker(ekfPts[ekfPts.length - 1], {{
      radius: 6, color: '#111827', fillColor: '#facc15', fillOpacity: 1
    }}).bindPopup('Finish EKF').addTo(ekfLayer);
  }}
  ekfLayer.addTo(map);

  L.control.layers(
    {{ 'Google Satelit': googleSat, 'Esri Satelit': esriSat, 'OpenStreetMap': osm }},
    {{ 'Raw GPS (Titik)': rawLayer, 'EKF Path (Garis)': ekfLayer }}
  ).addTo(map);

  const boundsPts = rawPts.map(p => [p.lat, p.lon]).concat(ekfPts);
  if (boundsPts.length > 0) {{
    map.fitBounds(L.latLngBounds(boundsPts).pad(0.2));
  }}

  const info = L.control({{ position: 'bottomleft' }});
  info.onAdd = function() {{
    const div = L.DomUtil.create('div', 'info-box');
    div.innerHTML = `
      <b>{bag_name}</b><br>
      <span class="dot" style="background:#ef4444;"></span>Raw GPS: ${{rawPts.length}} titik (${{ {raw_path_dist:.2f} }} m)<br>
      <span class="line" style="background:#22c55e;"></span>EKF Path: ${{{flt_path_dist:.2f}}} m (disp ${{{flt_disp:.2f}}} m)<br>
      <span class="dot" style="background:#3b82f6;"></span>Start &nbsp;
      <span class="dot" style="background:#facc15;border:1px solid #111;"></span>Finish
    `;
    return div;
  }};
  info.addTo(map);
</script>
</body>
</html>
"""
    map_path = os.path.join(report_dir, "05_map_trajectory.html")
    with open(map_path, "w", encoding="utf-8") as f:
        f.write(html)


def main(args=None):
    raw_argv = sys.argv[1:]
    cli_argv = []
    in_ros_args = False
    for tok in raw_argv:
        if tok == "--ros-args":
            in_ros_args = True
            continue
        if in_ros_args:
            continue
        cli_argv.append(tok)

    parser = argparse.ArgumentParser(
        description="Log GPS ke CSV secara live, atau ekstrak CSV + grafik analisis dari ros2 bag."
    )
    parser.add_argument("bag_folder", nargs="?", help="Opsional: path ke folder ros2 bag untuk ekspor & grafik.")
    parser.add_argument("-o", "--output", default=None, help="Path file CSV output.")
    parser.add_argument("--out-dir", default=None, help="Folder output untuk grafik & laporan.")
    parser.add_argument("--start-s", type=float, default=0.0, help="Potong awal rekaman mulai detik ke-N.")
    parser.add_argument("--end-s", type=float, default=None, help="Potong akhir rekaman sampai detik ke-N.")
    parser.add_argument("--no-plots", action="store_true", help="Hanya ekspor CSV tanpa membuat grafik.")
    parsed = parser.parse_args(cli_argv)

    if parsed.bag_folder:
        export_bag_to_csv(
            parsed.bag_folder,
            parsed.output,
            make_plots=not parsed.no_plots,
            out_dir=parsed.out_dir,
            start_s=parsed.start_s,
            end_s=parsed.end_s,
        )
        return

    _run_live_node(parsed.output)


if __name__ == "__main__":
    main()
