#full.py
"""
GUI LoRa Nav Monitor - FULL SENSOR (Dark Theme)
=================================================
"""

import os
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading
import queue
import time
import math
import traceback
from collections import deque

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# ------------------------- Konfigurasi -------------------------
BAUD_RATE = 115200
HISTORY_LEN = 200
FIELDS_EXPECTED = 20

FIELD_NAMES = [
    "seq", "rssi", "snr", "lat", "lon", "mx", "my", "mz", "heading",
    "dist_cm", "bumper", "gx", "gy", "gz", "ax", "ay", "az", "dt",
    "packetCount"
]

MAX_DIST_CM = 400

# ------------------------- Palet warna (dark theme) -------------------------
BG_APP      = "#151515"
BG_TOPBAR   = "#1c1c1c"
BG_CARD     = "#202020"
BORDER      = "#2e2e2e"
FG_TITLE    = "#f2f2f2"
FG_LABEL    = "#5fb3e8"
FG_VALUE    = "#f2f2f2"
FG_MUTED    = "#8a8a8a"
COLOR_OK    = "#3ddc84"
COLOR_BAD   = "#ff5c5c"
COLOR_WARN  = "#ffb74d"
COLOR_RSSI  = "#5fb3e8"
COLOR_SNR   = "#ffb74d"
COLOR_DIST  = "#3ddc84"


class SerialReader(threading.Thread):
    """Baca serial di thread terpisah, kirim baris mentah ke queue."""

    def __init__(self, port, baud, out_queue):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out_queue = out_queue
        self._stop_flag = threading.Event()
        self.ser = None

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=1)
        except Exception as e:
            self.out_queue.put(("ERROR", f"Gagal buka port {self.port}: {e}"))
            return

        self.out_queue.put(("STATUS", f"Terhubung ke {self.port} @ {self.baud}"))
        while not self._stop_flag.is_set():
            try:
                line = self.ser.readline().decode("utf-8", errors="ignore").strip()
            except Exception as e:
                self.out_queue.put(("ERROR", f"Serial error: {e}"))
                break
            if line:
                self.out_queue.put(("LINE", line))
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

    def stop(self):
        self._stop_flag.set()


class StatCard(ttk.Frame):
    """Satu kartu statistik: judul kecil biru di atas, nilai besar di bawah."""

    def __init__(self, parent, title, initial="-"):
        super().__init__(parent, style="Card.TFrame", padding=(12, 8))
        self.title_lbl = tk.Label(self, text=title.upper(), bg=BG_CARD, fg=FG_LABEL,
                                   font=("TkDefaultFont", 8, "bold"))
        self.title_lbl.pack(anchor="w")
        self.value_lbl = tk.Label(self, text=initial, bg=BG_CARD, fg=FG_VALUE,
                                   font=("TkDefaultFont", 14, "bold"))
        self.value_lbl.pack(anchor="w", pady=(3, 0))

    def set_value(self, text, color=None):
        self.value_lbl.config(text=text, fg=(color or FG_VALUE))


class LoraNavMonitorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("BASE STATION")
        self.root.geometry("1280x980")
        self.root.configure(bg=BG_APP)

        self._setup_style()

        self.msg_queue = queue.Queue()
        self.reader_thread = None
        self.got_first_packet = False

        self.rssi_hist = deque(maxlen=HISTORY_LEN)
        self.snr_hist = deque(maxlen=HISTORY_LEN)
        self.dist_hist = deque(maxlen=HISTORY_LEN)
        self.t_hist = deque(maxlen=HISTORY_LEN)
        self.t0 = time.time()

        self.rate_window = deque(maxlen=20)

        self._build_ui()
        self._poll_queue()

    # ------------------------- Style -------------------------
    def _setup_style(self):
        style = ttk.Style()
        style.theme_use("clam")

        style.configure("TFrame", background=BG_APP)
        style.configure("Top.TFrame", background=BG_TOPBAR)
        style.configure("Card.TFrame", background=BG_CARD, relief="flat")
        style.configure("TLabel", background=BG_APP, foreground=FG_VALUE)
        style.configure("TButton", background="#2b2b2b", foreground=FG_VALUE, borderwidth=0,
                         focusthickness=0, padding=6)
        style.map("TButton", background=[("active", "#3a3a3a")])
        style.configure("TCombobox", fieldbackground="#2b2b2b", background="#2b2b2b",
                         foreground=FG_VALUE, arrowcolor=FG_VALUE)

    # ------------------------- UI -------------------------
    def _build_ui(self):
        # ---- Top bar ----
        top = ttk.Frame(self.root, style="Top.TFrame", padding=12)
        top.pack(side=tk.TOP, fill=tk.X)

        tk.Label(top, text="Port:", bg=BG_TOPBAR, fg=FG_MUTED).pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(4, 8))
        self._refresh_ports()

        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=4)
        self.connect_btn = ttk.Button(top, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=4)

        tk.Label(top, text="BASE STATION", bg=BG_TOPBAR, fg=FG_TITLE,
                 font=("TkDefaultFont", 13, "bold")).pack(side=tk.LEFT, expand=True)

        self.status_dot = tk.Label(top, text="\u25CF", bg=BG_TOPBAR, fg=COLOR_BAD,
                                    font=("TkDefaultFont", 12, "bold"))
        self.status_text = tk.Label(top, text="DISCONNECTED", bg=BG_TOPBAR, fg=COLOR_BAD,
                                     font=("TkDefaultFont", 10, "bold"))
        self.status_text.pack(side=tk.RIGHT, padx=(4, 12))
        self.status_dot.pack(side=tk.RIGHT)

        # ---- Banner status data ----
        self.banner = tk.Label(self.root, text="MENUNGGU DATA...", bg="#202020", fg=FG_MUTED,
                                font=("TkDefaultFont", 16, "bold"), pady=14)
        self.banner.pack(side=tk.TOP, fill=tk.X, padx=12, pady=(12, 8))

        # ---- Body ----
        body = ttk.Frame(self.root, padding=(12, 0, 12, 12))
        body.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # === Baris atas: Compass + Sensor Depan (kiri atas) + kartu info ===
        info_row = ttk.Frame(body)
        info_row.pack(side=tk.TOP, fill=tk.X, pady=(0, 10))

        # -- Panel Compass --
        compass_panel = ttk.Frame(info_row, style="Card.TFrame", padding=10)
        compass_panel.pack(side=tk.LEFT, padx=(0, 8))

        tk.Label(compass_panel, text="COMPASS", bg=BG_CARD, fg=FG_LABEL,
                 font=("TkDefaultFont", 8, "bold")).pack(anchor="w")
        self.compass_canvas = tk.Canvas(compass_panel, width=140, height=140, bg=BG_CARD,
                                         highlightthickness=0)
        self.compass_canvas.pack(pady=(4, 2))
        self.heading_label_var = tk.StringVar(value="Heading: -- deg")
        tk.Label(compass_panel, textvariable=self.heading_label_var, bg=BG_CARD, fg=FG_VALUE,
                 font=("TkDefaultFont", 12, "bold")).pack()
        self._draw_compass(0)

        # -- Panel sensor jarak (ultrasonik), judul dipisah dari bumper --
        sensor_panel = ttk.Frame(info_row, style="Card.TFrame", padding=10)
        sensor_panel.pack(side=tk.LEFT, padx=(0, 8))

        tk.Label(sensor_panel, text="JARAK", bg=BG_CARD, fg=FG_LABEL,
                 font=("TkDefaultFont", 8, "bold")).pack(anchor="w")
        self.dist_canvas = tk.Canvas(sensor_panel, width=150, height=90, bg=BG_CARD,
                                      highlightthickness=0)
        self.dist_canvas.pack(pady=(4, 2))
        self.dist_label_var = tk.StringVar(value="-- cm")
        tk.Label(sensor_panel, textvariable=self.dist_label_var, bg=BG_CARD, fg=FG_VALUE,
                 font=("TkDefaultFont", 14, "bold")).pack()
        self._draw_distance_gauge(None)

        # judul terpisah buat bumper, karena ini sensor beda (bukan bagian ultrasonik)
        tk.Label(sensor_panel, text="BUMPER", bg=BG_CARD, fg=FG_LABEL,
                 font=("TkDefaultFont", 8, "bold")).pack(anchor="w", pady=(10, 0))
        self.bumper_indicator = tk.Label(sensor_panel, text="AMAN", bg="#1a2b1f", fg=COLOR_OK,
                                          font=("TkDefaultFont", 11, "bold"), width=13, pady=6)
        self.bumper_indicator.pack(pady=(4, 0))

        # -- Kartu info di kanan, beberapa baris --
        cards_col = ttk.Frame(info_row)
        cards_col.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        row1 = ttk.Frame(cards_col)
        row1.pack(fill=tk.X, pady=(0, 6))
        row2 = ttk.Frame(cards_col)
        row2.pack(fill=tk.X, pady=(0, 6))
        row3 = ttk.Frame(cards_col)
        row3.pack(fill=tk.X, pady=(0, 6))
        row4 = ttk.Frame(cards_col)
        row4.pack(fill=tk.X)

        # Row 1: link quality + packet rate
        self.card_rssi = StatCard(row1, "RSSI")
        self.card_snr = StatCard(row1, "SNR")
        self.card_rate = StatCard(row1, "Packet Rate")
        self.card_dt = StatCard(row1, "Interval (dt)")
        for c in (self.card_rssi, self.card_snr, self.card_rate, self.card_dt):
            c.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=3)

        self.card_seq = StatCard(row2, "Seq")
        self.card_pktcount = StatCard(row2, "Ack")
        self.card_loss = StatCard(row2, "Paket Hilang")
        self.card_success = StatCard(row2, "Success Rate")
        for c in (self.card_seq, self.card_pktcount, self.card_loss, self.card_success):
            c.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=3)

        self.card_lat = StatCard(row3, "Latitude")
        self.card_lon = StatCard(row3, "Longitude")
        for c in (self.card_lat, self.card_lon):
            c.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=3)

        self.card_gyro = StatCard(row4, "Gyro X / Y / Z (deg/s)")
        self.card_accel = StatCard(row4, "Accel X / Y / Z (m/s^2)")
        for c in (self.card_gyro, self.card_accel):
            c.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=3)

        # === Chart RSSI & SNR + Chart Jarak (berdampingan) ===
        charts_row = ttk.Frame(body)
        charts_row.pack(side=tk.TOP, fill=tk.BOTH, expand=True, pady=(0, 10))

        rssi_chart_frame = ttk.Frame(charts_row, style="Card.TFrame", padding=10)
        rssi_chart_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 5))

        tk.Label(rssi_chart_frame, text="RSSI & SNR", bg=BG_CARD, fg=FG_LABEL,
                 font=("TkDefaultFont", 9, "bold")).pack(anchor="w")

        self.fig_rssi = Figure(figsize=(5, 2.8), dpi=100, facecolor=BG_CARD)
        self.ax_rssi = self.fig_rssi.add_subplot(111)
        self.ax_rssi.set_facecolor(BG_CARD)
        self.ax_snr = self.ax_rssi.twinx()
        self.ax_snr.set_facecolor(BG_CARD)

        (self.rssi_line,) = self.ax_rssi.plot([], [], color=COLOR_RSSI, label="RSSI (dBm)", linewidth=1.6)
        (self.snr_line,) = self.ax_snr.plot([], [], color=COLOR_SNR, label="SNR (dB)", linewidth=1.6)

        for ax in (self.ax_rssi, self.ax_snr):
            ax.tick_params(colors=FG_MUTED, labelsize=8)
            for spine in ax.spines.values():
                spine.set_color(BORDER)

        self.ax_rssi.set_xlabel("waktu (s)", color=FG_MUTED, fontsize=8)
        self.ax_rssi.set_ylabel("RSSI (dBm)", color=COLOR_RSSI, fontsize=8)
        self.ax_snr.set_ylabel("SNR (dB)", color=COLOR_SNR, fontsize=8)

        lines = [self.rssi_line, self.snr_line]
        legend = self.ax_rssi.legend(lines, [l.get_label() for l in lines], loc="upper right",
                                      facecolor=BG_CARD, edgecolor=BORDER, fontsize=8)
        for text in legend.get_texts():
            text.set_color(FG_MUTED)
        self.fig_rssi.tight_layout()

        self.canvas_rssi = FigureCanvasTkAgg(self.fig_rssi, master=rssi_chart_frame)
        self.canvas_rssi.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=(6, 0))

        dist_chart_frame = ttk.Frame(charts_row, style="Card.TFrame", padding=10)
        dist_chart_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(5, 0))

        tk.Label(dist_chart_frame, text="JARAK", bg=BG_CARD, fg=FG_LABEL,
                 font=("TkDefaultFont", 9, "bold")).pack(anchor="w")

        self.fig_dist = Figure(figsize=(5, 2.8), dpi=100, facecolor=BG_CARD)
        self.ax_dist = self.fig_dist.add_subplot(111)
        self.ax_dist.set_facecolor(BG_CARD)
        (self.dist_line,) = self.ax_dist.plot([], [], color=COLOR_DIST, label="Jarak (cm)", linewidth=1.6)

        self.ax_dist.tick_params(colors=FG_MUTED, labelsize=8)
        for spine in self.ax_dist.spines.values():
            spine.set_color(BORDER)
        self.ax_dist.set_xlabel("waktu (s)", color=FG_MUTED, fontsize=8)
        self.ax_dist.set_ylabel("Jarak (cm)", color=COLOR_DIST, fontsize=8)
        legend2 = self.ax_dist.legend(loc="upper right", facecolor=BG_CARD, edgecolor=BORDER, fontsize=8)
        for text in legend2.get_texts():
            text.set_color(FG_MUTED)
        self.fig_dist.tight_layout()

        self.canvas_dist = FigureCanvasTkAgg(self.fig_dist, master=dist_chart_frame)
        self.canvas_dist.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=(6, 0))

        # === Log serial ===
        log_frame = ttk.Frame(body, style="Card.TFrame", padding=10)
        log_frame.pack(side=tk.TOP, fill=tk.BOTH)

        tk.Label(log_frame, text="SERIAL MONITOR", bg=BG_CARD, fg=FG_LABEL,
                 font=("TkDefaultFont", 9, "bold")).pack(anchor="w")

        self.log_text = tk.Text(log_frame, height=8, state="disabled", wrap="none",
                                 font=("Consolas", 9), bg="#111111", fg="#d0d0d0",
                                 insertbackground="#d0d0d0", relief="flat",
                                 highlightthickness=1, highlightbackground=BORDER)
        self.log_text.pack(fill=tk.BOTH, expand=True, pady=(6, 0))

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        virtual_port = "/tmp/ttyGPS_gui"
        if os.path.exists(virtual_port) and virtual_port not in ports:
            ports.insert(0, virtual_port)
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    # ------------------------- Connect / disconnect -------------------------
    def _toggle_connect(self):
        if self.reader_thread and self.reader_thread.is_alive():
            self.reader_thread.stop()
            self.reader_thread = None
            self.connect_btn.config(text="Connect")
            self._set_conn_status(False, "DISCONNECTED")
            return

        port = self.port_var.get()
        if not port:
            self._set_conn_status(False, "PILIH PORT DULU")
            return

        self.reader_thread = SerialReader(port, BAUD_RATE, self.msg_queue)
        self.reader_thread.start()
        self.connect_btn.config(text="Disconnect")
        self._set_conn_status(True, "CONNECTED")

    def _set_conn_status(self, ok, text):
        color = COLOR_OK if ok else COLOR_BAD
        self.status_dot.config(fg=color)
        self.status_text.config(text=text, fg=color)

    # ------------------------- Queue polling (main thread) -------------------------
    def _poll_queue(self):
        # PENTING: self.root.after(...) di paling bawah HARUS selalu
        # kepanggil, apapun yang terjadi di dalam loop ini. Sebelumnya,
        # kalau _handle_line() (atau update chart di dalamnya) melempar
        # exception yang gak ketangkep oleh "except queue.Empty", maka
        # baris reschedule di bawah gak pernah jalan -> GUI berhenti
        # update selamanya walau data terus masuk dari serial (persis
        # gejala "diterima sekali lalu berhenti").
        # Makanya sekarang SELURUH badan fungsi ini dibungkus try/except
        # umum, dan reschedule-nya dipindah ke "finally" supaya dijamin
        # tetap jalan apapun errornya.
        try:
            while True:
                kind, payload = self.msg_queue.get_nowait()
                if kind == "STATUS":
                    self._log(payload)
                elif kind == "ERROR":
                    self._set_conn_status(False, "ERROR")
                    self._log(payload)
                elif kind == "LINE":
                    try:
                        self._handle_line(payload)
                    except Exception:
                        # Jangan biarkan 1 baris data yang aneh
                        # mematikan seluruh loop polling.
                        err_text = traceback.format_exc()
                        print(err_text)  # tetap tercetak ke terminal buat debug
                        self._log("[ERROR] Gagal proses baris data, lihat terminal "
                                   "untuk detail traceback. Baris mentah: " + payload)
        except queue.Empty:
            pass
        except Exception:
            # Jaga-jaga kalau ada error tak terduga lain di luar
            # pemrosesan baris (misal dari self.msg_queue itu sendiri).
            print(traceback.format_exc())
        finally:
            self.root.after(50, self._poll_queue)

    def _handle_line(self, line):
        self._log(line)
        if not line.startswith("DATA,"):
            return

        parts = line.split(",")
        if len(parts) < FIELDS_EXPECTED:
            self._log(f"[PARSE] Jumlah field gak sesuai: dapat {len(parts)}, harusnya {FIELDS_EXPECTED}. "
                       f"Cek apakah firmware RX sudah versi terbaru (format field berubah).")
            return

        values = parts[1:FIELDS_EXPECTED]
        data = dict(zip(FIELD_NAMES, values))

        try:
            seq = int(data["seq"])
            rssi = float(data["rssi"])
            snr = float(data["snr"])
            lat = float(data["lat"])
            lon = float(data["lon"])
            mx, my, mz = int(data["mx"]), int(data["my"]), int(data["mz"])
            heading = float(data["heading"])
            dist_cm = int(data["dist_cm"])
            bumper = int(data["bumper"])
            gx, gy, gz = float(data["gx"]), float(data["gy"]), float(data["gz"])
            ax, ay, az = float(data["ax"]), float(data["ay"]), float(data["az"])
            dt = int(data["dt"])
            pkt_count = int(data["packetCount"])
        except (ValueError, KeyError) as e:
            self._log(f"[PARSE] Gagal parsing angka dari baris ini ({e}). Isi field: {values}")
            return

        if not self.got_first_packet:
            self.got_first_packet = True
            self.banner.config(text="DATA LIVE", fg=COLOR_OK, bg="#1a2b1f")

        # ---- Link quality & packet info ----
        self.card_rssi.set_value(f"{rssi:.0f} dBm")
        self.card_snr.set_value(f"{snr:.1f} dB")
        self.card_dt.set_value(f"{dt} ms")
        self.card_seq.set_value(f"{seq}")
        self.card_pktcount.set_value(f"{pkt_count}")

        if seq > 0:
            loss = max(0, seq - pkt_count)
            success_rate = (pkt_count / seq) * 100.0
            self.card_loss.set_value(f"{loss}")
            self.card_success.set_value(f"{success_rate:.1f} %")

        # ---- GPS ----
        self.card_lat.set_value(f"{lat:.6f}")
        self.card_lon.set_value(f"{lon:.6f}")

        # ---- IMU ----
        self.card_gyro.set_value(f"{gx:.1f} / {gy:.1f} / {gz:.1f}")
        self.card_accel.set_value(f"{ax:.2f} / {ay:.2f} / {az:.2f}")

        # ---- Compass (magnetometer asli) ----
        self.heading_label_var.set(f"Heading: {heading:.0f} deg")
        self._draw_compass(heading)

        # ---- Sensor depan: jarak & bumper ----
        if dist_cm < 0:
            self.dist_label_var.set("timeout")
        else:
            self.dist_label_var.set(f"{dist_cm} cm")
        self._draw_distance_gauge(dist_cm)

        if bumper == 1:
            self.bumper_indicator.config(text="KENA WOE!\nTIATI DONG", bg="#3a1414", fg=COLOR_BAD)
        else:
            self.bumper_indicator.config(text="AMAN", bg="#1a2b1f", fg=COLOR_OK)

        # ---- Update chart ----
        t = time.time() - self.t0
        self.t_hist.append(t)
        self.rssi_hist.append(rssi)
        self.snr_hist.append(snr)
        self.dist_hist.append(dist_cm if dist_cm >= 0 else float("nan"))
        self._update_charts()

        # ---- Update packet rate ----
        now = time.time()
        self.rate_window.append(now)
        while self.rate_window and now - self.rate_window[0] > 2.0:
            self.rate_window.popleft()
        if len(self.rate_window) >= 2:
            span = self.rate_window[-1] - self.rate_window[0]
            rate = (len(self.rate_window) - 1) / span if span > 0 else 0
            self.card_rate.set_value(f"{rate:.1f} pkt/s")

    def _update_charts(self):
        self.rssi_line.set_data(self.t_hist, self.rssi_hist)
        self.snr_line.set_data(self.t_hist, self.snr_hist)
        self.dist_line.set_data(self.t_hist, self.dist_hist)

        if self.t_hist:
            xmin, xmax = max(0, self.t_hist[0]), max(self.t_hist[-1], self.t_hist[0] + 1)
            self.ax_rssi.set_xlim(xmin, xmax)
            self.ax_dist.set_xlim(xmin, xmax)
        if self.rssi_hist:
            self.ax_rssi.set_ylim(min(self.rssi_hist) - 5, max(self.rssi_hist) + 5)
        if self.snr_hist:
            self.ax_snr.set_ylim(min(self.snr_hist) - 2, max(self.snr_hist) + 2)
        valid_dist = [d for d in self.dist_hist if d == d]  # buang NaN
        if valid_dist:
            self.ax_dist.set_ylim(0, max(valid_dist) + 20)

        self.canvas_rssi.draw_idle()
        self.canvas_dist.draw_idle()

    def _draw_compass(self, heading_deg):
        c = self.compass_canvas
        c.delete("all")
        cx, cy, r = 70, 70, 58

        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=BORDER, width=2)
        for label, ang in [("N", -90), ("E", 0), ("S", 90), ("W", 180)]:
            lx = cx + (r - 12) * math.cos(math.radians(ang))
            ly = cy + (r - 12) * math.sin(math.radians(ang))
            c.create_text(lx, ly, text=label, fill=FG_MUTED, font=("TkDefaultFont", 8, "bold"))

        ang_rad = math.radians(heading_deg - 90)
        ex = cx + (r - 8) * math.cos(ang_rad)
        ey = cy + (r - 8) * math.sin(ang_rad)
        c.create_line(cx, cy, ex, ey, fill=COLOR_RSSI, width=3, arrow=tk.LAST)
        c.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill=FG_VALUE, outline="")

    def _draw_distance_gauge(self, dist_cm):
        c = self.dist_canvas
        c.delete("all")
        w, h = 150, 36
        x0, y0 = 5, 32

        c.create_rectangle(x0, y0, x0 + w - 10, y0 + h, outline=BORDER, width=2)

        if dist_cm is None or dist_cm < 0:
            c.create_text(w / 2, y0 + h / 2, text="NO ECHO", fill=FG_MUTED,
                           font=("TkDefaultFont", 9, "bold"))
            return

        ratio = max(0.0, min(1.0, dist_cm / MAX_DIST_CM))
        fill_w = int((w - 10) * ratio)

        if dist_cm < 15:
            color = COLOR_BAD
        elif dist_cm < 40:
            color = COLOR_WARN
        else:
            color = COLOR_DIST

        if fill_w > 0:
            c.create_rectangle(x0, y0, x0 + fill_w, y0 + h, fill=color, outline="")

        c.create_text(x0, y0 + h + 9, text="0", fill=FG_MUTED, font=("TkDefaultFont", 7))
        c.create_text(x0 + w - 10, y0 + h + 9, text=f"{MAX_DIST_CM}cm", fill=FG_MUTED,
                      font=("TkDefaultFont", 7))

    def _log(self, text):
        self.log_text.config(state="normal")
        self.log_text.insert("end", text + "\n")
        self.log_text.see("end")
        num_lines = int(self.log_text.index("end-1c").split(".")[0])
        if num_lines > 500:
            self.log_text.delete("1.0", "50.0")
        self.log_text.config(state="disabled")


def main():
    root = tk.Tk()
    app = LoraNavMonitorApp(root)

    def on_close():
        if app.reader_thread:
            app.reader_thread.stop()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
