#!/usr/bin/env python3
"""
Hitung saran covariance dari rosbag (GPS, gyro z, compass yaw).

Cara pakai (terminal yang sudah source ROS 2 dan workspace-mu):
  python3 hitung_cov.py --diam bag_diam1 bag_diam2 --putar bag_putar1 --jalan bag_lurus1

  --diam  : bag saat rig DIAM       -> noise GPS, noise gyro z, noise compass saat diam
  --putar : bag saat PUTAR di tempat -> noise compass vs gyro, cek tanda gyro
  --jalan : bag saat JALAN lurus     -> noise GPS saat bergerak (perkiraan kasar)
Semua opsi boleh diisi lebih dari satu bag, dan boleh dipakai sebagian saja.
Topik yang dibaca: /gps/fix dan /imu/data_raw.
"""
import argparse
import math
import numpy as np

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def baca_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    tipe = {t.name: t.type for t in reader.get_all_topics_and_types()}
    gps, imu = [], []
    while reader.has_next():
        topik, data, t = reader.read_next()
        if topik == '/gps/fix':
            m = deserialize_message(data, get_message(tipe[topik]))
            if m.latitude != 0.0 and m.longitude != 0.0:
                gps.append((t * 1e-9, m.latitude, m.longitude))
        elif topik == '/imu/data_raw':
            m = deserialize_message(data, get_message(tipe[topik]))
            q = m.orientation
            yaw = 2.0 * math.atan2(q.z, q.w)
            imu.append((t * 1e-9, m.angular_velocity.z, yaw))
    return np.array(gps), np.array(imu)


def gps_ke_meter(gps):
    lat0, lon0 = gps[0, 1], gps[0, 2]
    y = (gps[:, 1] - lat0) * 110574.0
    x = (gps[:, 2] - lon0) * 111320.0 * math.cos(math.radians(lat0))
    return gps[:, 0], x, y


def waktu_rata(imu):
    """Stamp serial sering menumpuk, jadi pakai dt rata-rata."""
    n = len(imu)
    dur = imu[-1, 0] - imu[0, 0]
    return dur / (n - 1), n / dur


def analisa_diam(path):
    gps, imu = baca_bag(path)
    out = {}
    if len(gps) > 20:
        _, x, y = gps_ke_meter(gps)
        vx, vy = np.var(x, ddof=1), np.var(y, ddof=1)
        out['gps_var'] = 0.5 * (vx + vy)
        print(f"  GPS: {len(gps)} titik, std x={math.sqrt(vx):.2f} m, std y={math.sqrt(vy):.2f} m"
              f" -> varians rata-rata {out['gps_var']:.2f} m^2")
    else:
        print("  GPS: data kurang (<20 titik), dilewati")
    if len(imu) > 100:
        gz = imu[:, 1]
        out['gyro_var'] = np.var(gz, ddof=1)
        yaw = np.unwrap(imu[:, 2])
        out['yaw_var'] = np.var(yaw, ddof=1)
        print(f"  Gyro z: bias {np.mean(gz):+.4f} rad/s, std {math.sqrt(out['gyro_var']):.4f} rad/s"
              f" -> varians {out['gyro_var']:.6f}")
        print(f"  Yaw compass saat diam: std {math.degrees(math.sqrt(out['yaw_var'])):.2f} derajat"
              f" -> varians {out['yaw_var']:.5f} rad^2")
    return out


def analisa_putar(path):
    gps, imu = baca_bag(path)
    if len(imu) < 200:
        print("  IMU: data kurang, dilewati")
        return {}
    dt, rate = waktu_rata(imu)
    gz = imu[:, 1]
    yaw_c = np.unwrap(imu[:, 2])
    yaw_g = np.cumsum(gz) * dt
    # regresi yaw_c = a * yaw_g + b : a harus sekitar +1
    a, b = np.polyfit(yaw_g, yaw_c, 1)
    print(f"  Laju IMU sekitar {rate:.1f} Hz, total putaran compass {math.degrees(yaw_c[-1]-yaw_c[0]):+.0f} derajat")
    print(f"  Kemiringan compass vs gyro = {a:+.2f}  (harus sekitar +1.00)")
    if a < -0.5:
        print("  !! Tanda berlawanan: gz dan yaw compass berlawanan arah. Balik tanda gz atau yaw.")
    elif abs(a - 1.0) > 0.15:
        print("  !! Skala beda jauh dari 1: cek kalibrasi compass atau skala gyro.")
    # buang tren linear (drift bias gyro) lalu ukur sisa selisih
    sel = yaw_c - yaw_g
    t = np.arange(len(sel)) * dt
    p = np.polyfit(t, sel, 1)
    sisa = sel - np.polyval(p, t)
    var = float(np.var(sisa, ddof=1))
    print(f"  Selisih compass vs gyro (tren dibuang): std {math.degrees(math.sqrt(var)):.2f} derajat"
          f" -> varians {var:.5f} rad^2")
    return {'yaw_var': var}


def analisa_jalan(path, n=5):
    gps, imu = baca_bag(path)
    if len(gps) < 30:
        print("  GPS: data kurang, dilewati")
        return {}
    _, x, y = gps_ke_meter(gps)
    k = np.ones(n) / n
    sisa = []
    for v in (x, y):
        halus = np.convolve(v, k, mode='valid')
        s = v[n // 2: n // 2 + len(halus)] - halus
        sisa.append(np.var(s, ddof=1) / (1.0 - 1.0 / n))
    var = 0.5 * (sisa[0] + sisa[1])
    print(f"  GPS saat jalan (kasar): std {math.sqrt(var):.2f} m -> varians {var:.2f} m^2")
    return {'gps_var': var}


def ringkas(nama, daftar, faktor, satuan=''):
    if not daftar:
        return
    med = float(np.median(daftar))
    mx = float(np.max(daftar))
    print(f"  {nama}: median {med:.5f}, terbesar {mx:.5f}  -> saran {med * faktor:.5f}{satuan}"
          f"  (median x {faktor})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--diam', nargs='*', default=[])
    ap.add_argument('--putar', nargs='*', default=[])
    ap.add_argument('--jalan', nargs='*', default=[])
    a = ap.parse_args()

    gps_v, gyro_v, yaw_v = [], [], []
    for p in a.diam:
        print(f"\n[DIAM] {p}")
        r = analisa_diam(p)
        gps_v += [r['gps_var']] if 'gps_var' in r else []
        gyro_v += [r['gyro_var']] if 'gyro_var' in r else []
    for p in a.putar:
        print(f"\n[PUTAR] {p}")
        r = analisa_putar(p)
        yaw_v += [r['yaw_var']] if 'yaw_var' in r else []
    for p in a.jalan:
        print(f"\n[JALAN] {p}")
        r = analisa_jalan(p)
        gps_v += [r['gps_var']] if 'gps_var' in r else []

    print("\n===== SARAN COVARIANCE (pakai median antar sesi, dikali faktor aman) =====")
    ringkas("GPS pos_var (m^2)        ", gps_v, 1.5)
    ringkas("Compass yaw cov[8] (rad^2)", yaw_v, 1.5)
    ringkas("Gyro z cov[8] ((rad/s)^2) ", gyro_v, 2.0)
    print("\nCatatan: kalau 'terbesar' jauh di atas 'median' (lebih dari 2-3 kali),")
    print("sesi itu kondisinya jelek. Putuskan apakah kondisi itu sering ada di rute robot.")
    print("Isi ke readserial.py: pos_var, orientation_covariance[8], angular_velocity_covariance[8].")


if __name__ == '__main__':
    main()
