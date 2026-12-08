#!/usr/bin/env python3
"""
ODOMETRI RODA DUMMY (SIMULASI). Tulis begitu di laporan.

Menerbitkan nav_msgs/Odometry di /odom_roda dengan profil kecepatan yang TIDAK konstan:
diam -> percepat -> jalan (kecepatan bergoyang pelan + noise) -> perlambat -> diam.
Total jarak profil diskalakan persis sama dengan --distance.

Cara pakai (robot dibawa jalan lurus ke depan, sambil ikut aba-aba di terminal):
  python3 odom_dummy.py --ros-args -p distance:=10.0 -p v_max:=0.5

  1. Letakkan robot di titik start, hadap arah jalan. Diam.
  2. Jalankan skrip. Tekan ENTER saat siap.
  3. Hitung mundur muncul. Saat tertulis MULAI JALAN, mulai melangkah.
  4. Terminal menulis 'harusnya sudah di X m' tiap detik, supaya langkah lu bisa menyesuaikan.
  5. Berhenti saat tertulis BERHENTI. Skrip terus menerbitkan kecepatan 0 sampai Ctrl+C.

Hanya untuk LIVE (jangan dijalankan saat replay bag dengan use_sim_time).
Rekam /odom_roda di bag yang sama dengan sensor lain, supaya replay-nya konsisten.
"""
import math
import random
import threading
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def build_profile(distance, v_max, t_acc, t_dec, wobble, hz):
    """Profil kecepatan trapesium + goyangan di fase jalan, total jarak = distance.

    Return (v, cum, dt): v = kecepatan tiap langkah (m/s), cum = jarak kumulatif (m).
    """
    cruise_dist = distance - 0.5 * v_max * (t_acc + t_dec)
    if cruise_dist <= 0:
        raise ValueError("distance terlalu pendek untuk v_max, t_acc, t_dec ini. "
                         "Perbesar distance atau kecilkan v_max/t_acc/t_dec.")
    t_cruise = cruise_dist / v_max
    total_t = t_acc + t_cruise + t_dec
    dt = 1.0 / hz
    n = int(total_t * hz) + 1

    v = []
    for i in range(n):
        t = i * dt
        if t < t_acc:
            base = v_max * t / t_acc
        elif t < t_acc + t_cruise:
            base = v_max + wobble * math.sin(2 * math.pi * (t - t_acc) / 5.0)
        else:
            base = max(v_max * (1.0 - (t - t_acc - t_cruise) / t_dec), 0.0)
        v.append(base)

    k = distance / (sum(v) * dt)          # skala supaya integral = distance
    v = [x * k for x in v]

    cum, s = [], 0.0
    for x in v:
        s += x * dt
        cum.append(s)
    return v, cum, dt


class OdomDummy(Node):
    def __init__(self):
        super().__init__('odom_dummy')
        defaults = {
            'distance': 900.0,
            'v_max': 1.0,
            't_acc': 3.0,
            't_dec': 3.0,
            'wobble': 0.0,
            'noise': 0.001,
            'scale': 1.0,
            'cov_moving': 0.05,
            'cov_still': 0.01,
            'hz': 20.0,
            'countdown': 3,
            'topic': '/odom_roda',
        }
        for k, val in defaults.items():
            self.declare_parameter(k, val)
        p = {k: self.get_parameter(k).value for k in defaults}
        self.p = p

        self.v, self.cum, self.dt = build_profile(
            p['distance'], p['v_max'], p['t_acc'], p['t_dec'], p['wobble'], p['hz'])
        self.total_t = len(self.v) * self.dt

        self.pub = self.create_publisher(Odometry, p['topic'], 10)
        self.start_t = None
        self._last_log = -1
        self._done_logged = False

        self.get_logger().info(
            f"ODOMETRI DUMMY (SIMULASI): jarak {p['distance']} m, v_max {p['v_max']} m/s, "
            f"durasi sekitar {self.total_t:.1f} s. Menerbitkan {p['topic']} (diam, vx = 0).")
        threading.Thread(target=self._wait_enter, daemon=True).start()
        self.create_timer(1.0 / p['hz'], self._tick)

    def _wait_enter(self):
        print("\nRobot di titik start, hadap arah jalan, DIAM. Tekan ENTER untuk mulai...", flush=True)
        input()
        for i in range(int(self.p['countdown']), 0, -1):
            print(f"  {i} ...", flush=True)
            time.sleep(1.0)
        self.start_t = time.monotonic()
        print("start jalan lekku", flush=True)
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       
    def _tick(self):
        p = self.p
        vx, moving, cov, dist = 0.0, False, p['cov_still'], 0.0

        if self.start_t is not None:
            el = time.monotonic() - self.start_t
            idx = int(el / self.dt)
            if idx < len(self.v):
                moving, cov, dist = True, p['cov_moving'], self.cum[idx]
                vx = self.v[idx] * p['scale'] + random.gauss(0.0, p['noise'])
                sec = int(el)
                if sec != self._last_log:
                    self._last_log = sec
                    self.get_logger().info(
                        f"t={el:4.1f}s  harusnya sudah di {dist:5.2f} m  v={self.v[idx]:.2f} m/s")
            else:
                dist = self.cum[-1]
                if not self._done_logged:
                    self._done_logged = True
                    print(f">>> BERHENTI. Total jarak profil {dist:.2f} m. "
                          f"Ukur jarak asli pakai meteran. Ctrl+C kalau sudah selesai merekam. <<<", flush=True)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = float(vx)
        # covariance twist 6x6 baris-baris: [0] vx, [7] vy, [14] vz, [21] vroll, [28] vpitch, [35] vyaw
        msg.twist.covariance[0] = float(cov)     # vx dipakai EKF, jangan 0
        for i in (7, 14, 21, 28, 35):
            msg.twist.covariance[i] = 1.0e3   # 'tidak diketahui', tidak dipakai EKF
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDummy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()