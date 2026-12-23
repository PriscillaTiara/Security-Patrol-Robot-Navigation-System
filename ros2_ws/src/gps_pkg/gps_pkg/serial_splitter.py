#!/usr/bin/env python3
"""
serial_splitter.py
===================
Buka port serial FISIK sekali doang, terus relay setiap baris yang masuk
ke beberapa "virtual port" (dibikin pakai pty). Program lain (readserial.py,
full.py) tinggal baca dari virtual port ini -- gak perlu rebutan port asli.

Virtual port yang dibikin:
  /tmp/ttyGPS_ros  -> buat readserial.py (ROS2)
  /tmp/ttyGPS_gui  -> buat full.py (GUI dashboard)
"""

import os
import pty
import time
import serial

REAL_PORT = '/dev/ttyUSB0'   # sesuaikan kalau port fisik kamu beda
BAUDRATE  = 115200

VIRTUAL_LINKS = [
    '/tmp/ttyGPS_ros',
    '/tmp/ttyGPS_gui',
]


def make_virtual_port(link_path):
    master_fd, slave_fd = pty.openpty()
    slave_name = os.ttyname(slave_fd)
    if os.path.islink(link_path) or os.path.exists(link_path):
        os.remove(link_path)
    os.symlink(slave_name, link_path)
    return master_fd


def main():
    masters = []
    for link in VIRTUAL_LINKS:
        m = make_virtual_port(link)
        masters.append(m)
        print(f"[splitter] Virtual port siap: {link} -> {os.ttyname(m)}")

    print(f"[splitter] Membuka port fisik {REAL_PORT} @ {BAUDRATE} baud...")
    ser = None
    while ser is None:
        try:
            ser = serial.Serial(REAL_PORT, BAUDRATE, timeout=1)
        except serial.SerialException as e:
            print(f"[splitter] Gagal buka {REAL_PORT}: {e} -- coba lagi 2 detik...")
            time.sleep(2.0)

    print("[splitter] Siap relay data ke semua virtual port. Ctrl+C buat stop.")

    try:
        while True:
            line = ser.readline()
            if line:
                for m in masters:
                    try:
                        os.write(m, line)
                    except OSError:
                        pass
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == '__main__':
    main()
