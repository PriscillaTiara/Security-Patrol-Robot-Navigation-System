#mappp.py
import sys
import os
import threading
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, Imu
from std_msgs.msg import Float32, Float64

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout,
    QLabel, QRadioButton, QPushButton, QButtonGroup
)
from PyQt5.QtGui import QPainter, QColor, QPen, QBrush, QPolygon, QFont
from PyQt5.QtCore import QObject, pyqtSignal, QUrl, QPoint, QRect, Qt
from PyQt5.QtWebEngineWidgets import QWebEngineView, QWebEngineSettings
from nav_msgs.msg import Odometry


class CompassWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.heading = 0.0
        self.setMinimumSize(160, 160)

    def set_heading(self, heading):
        self.heading = heading
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w, h = self.width(), self.height()
        dial_h = max(100, h - 28)
        cx, cy = w // 2, dial_h // 2
        r = min(w, dial_h) // 2 - 8

        # Lingkaran tipis semi-transparan
        painter.setPen(QPen(QColor("#cccccc"), 2))
        painter.setBrush(QBrush(QColor("#f9f9f9")))
        painter.drawEllipse(cx - r, cy - r, r * 2, r * 2)

        # Label N/S/E/W
        for label, angle in [("N", 0), ("E", 90), ("S", 180), ("W", 270)]:
            rad = math.radians(angle)
            lx = cx + int((r - 14) * math.sin(rad))
            ly = cy - int((r - 14) * math.cos(rad))
            color = QColor("#e74c3c") if label == "N" else QColor("#444444")
            painter.setPen(QPen(color))
            painter.drawText(lx - 6, ly + 6, label)

        # Tick marks
        painter.setPen(QPen(QColor(180, 180, 180, 200), 1))
        for deg in range(0, 360, 30):
            rad = math.radians(deg)
            x1 = cx + int((r - 3)  * math.sin(rad))
            y1 = cy - int((r - 3)  * math.cos(rad))
            x2 = cx + int((r - 9) * math.sin(rad))
            y2 = cy - int((r - 9) * math.cos(rad))
            painter.drawLine(x1, y1, x2, y2)

        # Jarum
        painter.translate(cx, cy)
        painter.rotate(self.heading)

        needle_len = r - 18
        tail_len   = r - 45

        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(QColor("#e74c3c")))
        painter.drawPolygon(QPolygon([
            QPoint(0, -needle_len), QPoint(6, 5),
            QPoint(0, 0),           QPoint(-6, 5)
        ]))

        painter.setBrush(QBrush(QColor("#aaaaaa")))
        painter.drawPolygon(QPolygon([
            QPoint(0, tail_len), QPoint(5, -3),
            QPoint(0, 0),        QPoint(-5, -3)
        ]))

        painter.setBrush(QBrush(QColor("#333333")))
        painter.setPen(QPen(QColor("#ffffff"), 1))
        painter.drawEllipse(-5, -5, 10, 10)
        painter.resetTransform()

        # Teks heading dalam badge putih agar kontras di atas peta gelap
        badge = QRect(cx - 45, cy + r + 6, 90, 22)
        painter.setPen(QPen(QColor("#cccccc"), 1))
        painter.setBrush(QBrush(QColor(255, 255, 255, 240)))
        painter.drawRoundedRect(badge, 6, 6)
        painter.setPen(QPen(QColor("#111111")))
        font = QFont(painter.font())
        font.setPointSize(10)
        font.setBold(True)
        painter.setFont(font)
        painter.drawText(badge, Qt.AlignCenter, f"{self.heading:.1f}°")


# =========================================================
# GPS WINDOW
# =========================================================
class GPSWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SECURITY PATROL ROBOT RE-054 TRACKING")
        self.resize(1100, 700)
        self._current_mode = 'raw'
        self._heading_source = 'game'
        self._raw_headings = {'game': None, 'mag': None}
        self._ekf_heading = 0.0

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # ── Panel tombol mode tracking
        panel_widget = QWidget()
        panel_widget.setFixedHeight(38)
        panel = QHBoxLayout(panel_widget)
        panel.setContentsMargins(8, 4, 8, 4)
        panel.addWidget(QLabel("Mode Tampilan:"))

        self.rb_raw  = QRadioButton("Raw GPS (MERAH)")
        self.rb_raw.setChecked(True)
        self.rb_raw.setStyleSheet("color:red; font-weight:bold")

        self.rb_ekf  = QRadioButton("EKF FILTERED ROBOT TRACKING")
        self.rb_ekf.setStyleSheet("color:#b8860b; font-weight:bold")

        self.rb_both = QRadioButton("BOTH (Raw Titik + EKF Path)")
        self.rb_both.setStyleSheet("color:#16a34a; font-weight:bold")

        self.rb_none = QRadioButton("NO TRACKING")
        self.rb_none.setStyleSheet("color:blue; font-weight:bold")

        self.mode_group = QButtonGroup(self)
        self.mode_group.addButton(self.rb_raw)
        self.mode_group.addButton(self.rb_ekf)
        self.mode_group.addButton(self.rb_both)
        self.mode_group.addButton(self.rb_none)

        self.btn_reset = QPushButton("Reset Tracking")
        self.btn_reset.setStyleSheet("background:#ffcccc; font-weight:bold")

        self.lbl_heading = QLabel("Heading (Accel+Gyro): --")
        self.lbl_heading.setStyleSheet(
            "background:#eef2f7; border:1px solid #cbd5e1; border-radius:4px; "
            "padding:2px 8px; font-weight:bold; color:#111111;"
        )

        panel.addWidget(self.rb_raw)
        panel.addWidget(self.rb_ekf)
        panel.addWidget(self.rb_both)
        panel.addWidget(self.rb_none)
        panel.addWidget(self.btn_reset)
        panel.addStretch()
        panel.addWidget(self.lbl_heading)

        main_layout.addWidget(panel_widget)

        # ── Panel toggle sumber heading (Accel+Gyro vs Magneto)
        head_widget = QWidget()
        head_widget.setFixedHeight(34)
        head_widget.setStyleSheet("background:#f5f7fa; border-bottom:1px solid #dce3ea;")
        head_bar = QHBoxLayout(head_widget)
        head_bar.setContentsMargins(8, 2, 8, 2)
        head_bar.addWidget(QLabel("Sumber Heading:"))

        self.rb_head_game = QRadioButton("Accel+Gyro (0x08)")
        self.rb_head_game.setChecked(True)
        self.rb_head_game.setStyleSheet("color:#1f4e79; font-weight:bold")

        self.rb_head_mag = QRadioButton("Magneto (0x05)")
        self.rb_head_mag.setStyleSheet("color:#8e44ad; font-weight:bold")

        self.head_group = QButtonGroup(self)
        self.head_group.addButton(self.rb_head_game)
        self.head_group.addButton(self.rb_head_mag)

        self.lbl_head_game = QLabel("Accel+Gyro: --")
        self.lbl_head_game.setStyleSheet("color:#1f4e79; font-weight:bold; padding:0 6px;")
        self.lbl_head_mag = QLabel("Magneto: --")
        self.lbl_head_mag.setStyleSheet("color:#8e44ad; font-weight:bold; padding:0 6px;")

        head_bar.addWidget(self.rb_head_game)
        head_bar.addWidget(self.rb_head_mag)
        head_bar.addStretch()
        head_bar.addWidget(self.lbl_head_game)
        head_bar.addWidget(self.lbl_head_mag)

        main_layout.addWidget(head_widget)

        # ── Container peta + compass overlay
        map_container = QWidget()
        map_container.setContentsMargins(0, 0, 0, 0)
        map_layout = QVBoxLayout(map_container)
        map_layout.setContentsMargins(0, 0, 0, 0)

        self.web = QWebEngineView(map_container)
        self.web.settings().setAttribute(
            QWebEngineSettings.LocalContentCanAccessRemoteUrls, True
        )
        map_layout.addWidget(self.web)
        self._map_ready = False
        self._pending_map_js = []
        self.web.loadFinished.connect(self._on_map_load_finished)

        # Compass overlay — ditaruh di atas peta, pojok kanan bawah
        self.compass = CompassWidget(map_container)
        self.compass.setFixedSize(160, 188)
        self.compass.raise_()

        main_layout.addWidget(map_container)

        # Posisi compass akan diset saat resize
        self._map_container = map_container

        self.map_file = os.path.join(
            os.path.dirname(os.path.realpath(__file__)),
            "tracking_map.html"
        )
        self.init_map_html(1.118489, 104.048447)
        self.web.setUrl(QUrl.fromLocalFile(self.map_file))

        self.rb_raw.toggled.connect(lambda checked:  self._on_switch("raw")  if checked else None)
        self.rb_ekf.toggled.connect(lambda checked:  self._on_switch("ekf")  if checked else None)
        self.rb_both.toggled.connect(lambda checked: self._on_switch("both") if checked else None)
        self.rb_none.toggled.connect(lambda checked: self._on_switch("none") if checked else None)
        self.rb_head_game.toggled.connect(lambda checked: self._on_heading_switch("game") if checked else None)
        self.rb_head_mag.toggled.connect(lambda checked:  self._on_heading_switch("mag")  if checked else None)
        self.btn_reset.clicked.connect(self.reset_path)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._reposition_compass()

    def showEvent(self, event):
        super().showEvent(event)
        self._reposition_compass()

    def _reposition_compass(self):
        if hasattr(self, 'compass') and hasattr(self, '_map_container'):
            cw = self.compass.width()
            ch = self.compass.height()
            mw = self._map_container.width()
            mh = self._map_container.height()
            # Pojok kanan bawah (beri ruang di atas watermark Leaflet)
            self.compass.move(mw - cw - 12, mh - ch - 22)
            self.compass.raise_()

    def _on_switch(self, mode):
        self._current_mode = mode
        self.switch(mode)
        self._refresh_compass_ui()

    def _on_heading_switch(self, source):
        self._heading_source = source
        deg = self._raw_headings.get(source)
        if deg is not None:
            self.update_heading_map('raw', deg)
        self._refresh_compass_ui()

    def _refresh_compass_ui(self):
        if self._current_mode in ('ekf', 'both'):
            self.compass.set_heading(self._ekf_heading)
            self.lbl_heading.setText(f"Heading (EKF): {self._ekf_heading:.1f}°")
            return
        deg = self._raw_headings.get(self._heading_source)
        label = "Accel+Gyro" if self._heading_source == 'game' else "Magneto"
        if deg is not None:
            self.compass.set_heading(deg)
            self.lbl_heading.setText(f"Heading ({label}): {deg:.1f}°")
        else:
            self.compass.set_heading(0.0)
            self.lbl_heading.setText(f"Heading ({label}): --")

    def init_map_html(self, lat, lon):
        html = f"""<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8"/>
<link rel="stylesheet" href="leaflet/leaflet.css"/>
<script src="leaflet/leaflet.js"></script>
<style>
html, body {{ margin:0; padding:0; }}
#map {{ width:100%; height:100vh; }}
</style>
</head>
<body>
<div id="map"></div>
<script>
var map = L.map('map', {{
  minZoom: 12,
  maxZoom: 21
}}).setView([{lat}, {lon}], 18);

var satLayer = L.tileLayer('https://mt1.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}', {{
  minZoom: 12, maxZoom: 21, maxNativeZoom: 20,
  attribution: 'Google Satellite'
}});

var terrainLayer = L.tileLayer('https://mt1.google.com/vt/lyrs=p&x={{x}}&y={{y}}&z={{z}}', {{
  minZoom: 12, maxZoom: 21, maxNativeZoom: 15,
  attribution: 'Google Terrain'
}});

var topoLayer = L.tileLayer('https://a.tile.opentopomap.org/{{z}}/{{x}}/{{y}}.png', {{
  minZoom: 12, maxZoom: 21, maxNativeZoom: 17,
  attribution: 'OpenTopoMap'
}});

var osmLayer = L.tileLayer('https://tile.openstreetmap.org/{{z}}/{{x}}/{{y}}.png', {{
  minZoom: 12, maxZoom: 21, maxNativeZoom: 19,
  attribution: 'OpenStreetMap'
}});

var offlineGroup = L.layerGroup(
  [15, 16, 17, 18, 19].map(function(nativeZoom) {{
    return L.tileLayer('tiles/{{z}}/{{x}}/{{y}}.png', {{
      minZoom: 15, maxZoom: 21,
      maxNativeZoom: nativeZoom,
      errorTileUrl: 'data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw=='
    }});
  }})
);

satLayer.addTo(map);

L.control.layers({{
  'Google Satellite': satLayer,
  'Google Terrain': terrainLayer,
  'OpenTopoMap (Contour)': topoLayer,
  'OpenStreetMap': osmLayer,
  'Offline Tiles': offlineGroup
}}, null, {{ collapsed: false, position: 'topright' }}).addTo(map);

var rawPath = L.polyline([], {{
  color:'red', weight:4, opacity:0.9,
  lineJoin:'round', lineCap:'round'
}}).addTo(map);

var rawDots = L.layerGroup();

var ekfPath = L.polyline([], {{
  color:'#22c55e', weight:4, opacity:0.95,
  lineJoin:'round', lineCap:'round'
}}).addTo(map);

function makeArrowIcon(color, heading) {{
  var svg = '<svg xmlns="http://www.w3.org/2000/svg" width="40" height="40" viewBox="0 0 40 40">'
    + '<g transform="rotate(' + heading + ', 20, 20)">'
    + '<polygon points="20,8 27,28 20,24 13,28" fill="' + color + '" stroke="white" stroke-width="1.5"/>'
    + '</g></svg>';
  return L.divIcon({{ html:svg, className:'', iconSize:[40,40], iconAnchor:[20,20] }});
}}

var rawMarker = L.marker([{lat},{lon}], {{ icon: makeArrowIcon('red',    0) }}).addTo(map);
var ekfMarker = L.marker([{lat},{lon}], {{ icon: makeArrowIcon('yellow', 0) }}).addTo(map);

map.removeLayer(ekfPath);
map.removeLayer(ekfMarker);

var currentMode = 'raw';

function updatePosition(mode, lat, lon, heading) {{
  var p = L.latLng(lat, lon);
  if (mode === 'raw') {{
    rawPath.addLatLng(p);
    L.circleMarker(p, {{
      radius: 3.5, color: '#b91c1c', weight: 1,
      fillColor: '#ef4444', fillOpacity: 0.85
    }}).addTo(rawDots);
    rawMarker.setLatLng(p);
    rawMarker.setIcon(makeArrowIcon('red', heading));
    if (currentMode === 'raw') map.setView(p);
  }}
  if (mode === 'ekf') {{
    ekfPath.addLatLng(p);
    ekfMarker.setLatLng(p);
    ekfMarker.setIcon(makeArrowIcon('yellow', heading));
    if (currentMode === 'ekf' || currentMode === 'both') map.setView(p);
  }}
}}

function updateHeading(mode, heading) {{
  if (mode === 'raw') {{
    rawMarker.setIcon(makeArrowIcon('red',    heading));
  }} else {{
    ekfMarker.setIcon(makeArrowIcon('yellow', heading));
  }}
}}

function switchLayer(mode) {{
  currentMode = mode;
  if (mode === 'raw') {{
    map.addLayer(rawPath);    map.addLayer(rawMarker);
    map.removeLayer(rawDots);
    map.removeLayer(ekfPath); map.removeLayer(ekfMarker);
  }} else if (mode === 'ekf') {{
    map.addLayer(ekfPath);    map.addLayer(ekfMarker);
    map.removeLayer(rawPath); map.removeLayer(rawMarker);
    map.removeLayer(rawDots);
  }} else if (mode === 'both') {{
    map.removeLayer(rawPath); map.removeLayer(rawMarker);
    map.addLayer(rawDots);
    map.addLayer(ekfPath);    map.addLayer(ekfMarker);
  }} else {{
    map.removeLayer(rawPath);  map.removeLayer(rawMarker);
    map.removeLayer(rawDots);
    map.removeLayer(ekfPath);  map.removeLayer(ekfMarker);
  }}
}}

function clearPath() {{
  rawPath.setLatLngs([]);
  rawDots.clearLayers();
  ekfPath.setLatLngs([]);
}}
</script>
</body>
</html>"""
        with open(self.map_file, "w") as f:
            f.write(html)

    def on_raw_pos(self, lat, lon):
        deg = self._raw_headings.get(self._heading_source)
        self.update_map('raw', lat, lon, 0.0 if deg is None else deg)

    def on_ekf_pos(self, lat, lon):
        self.update_map('ekf', lat, lon, self._ekf_heading)

    def on_raw_heading(self, source, heading):
        self._raw_headings[source] = heading
        if source == 'game':
            self.lbl_head_game.setText(f"Accel+Gyro: {heading:.1f}°")
        else:
            self.lbl_head_mag.setText(f"Magneto: {heading:.1f}°")
        if source == self._heading_source:
            self.update_heading_map('raw', heading)
            if self._current_mode not in ('ekf', 'both'):
                self._refresh_compass_ui()

    def on_ekf_heading(self, heading):
        self._ekf_heading = heading
        self.update_heading_map('ekf', heading)
        if self._current_mode in ('ekf', 'both'):
            self._refresh_compass_ui()

    def update_map(self, mode, lat, lon, heading):
        self._run_map_js(f"updatePosition('{mode}', {lat}, {lon}, {heading});")

    def update_heading_map(self, mode, heading):
        self._run_map_js(f"updateHeading('{mode}', {heading});")

    def switch(self, mode):
        self._run_map_js(f"switchLayer('{mode}');")

    def reset_path(self):
        self._run_map_js("clearPath();")

    def _run_map_js(self, script):
        if self._map_ready:
            self.web.page().runJavaScript(script)
        else:
            self._pending_map_js.append(script)

    def _on_map_load_finished(self, ok):
        if not ok:
            return
        self._map_ready = True
        for script in self._pending_map_js:
            self.web.page().runJavaScript(script)
        self._pending_map_js.clear()


# =========================================================
# ROS NODE
# =========================================================
class GPSNode(Node, QObject):
    raw_pos_signal     = pyqtSignal(float, float)
    ekf_pos_signal     = pyqtSignal(float, float)
    raw_heading_signal = pyqtSignal(str, float)   # ('game'|'mag', deg)
    ekf_heading_signal = pyqtSignal(float)

    def __init__(self):
        Node.__init__(self, 'gps_gui_node')
        QObject.__init__(self)

        self._has_compass_heading = False
        self._has_compass_cf = False
        self._has_compass_mag = False

        self.create_subscription(NavSatFix, '/gps/fix',
                                 self.cb_raw, 10)
        self.create_subscription(NavSatFix, '/gps/filtered',
                                 self.cb_ekf, 10)
        self.create_subscription(Float32, '/compass/heading',
                                 self.cb_heading_raw, 10)
        self.create_subscription(Float64, '/compass/heading_cf',
                                 self.cb_heading_cf, 10)
        self.create_subscription(Imu, '/imu/data_raw',
                                 self.cb_imu_raw, 20)
        self.create_subscription(Float32, '/compass/heading_mag',
                                 self.cb_heading_mag, 10)
        self.create_subscription(Imu, '/imu/data_mag',
                                 self.cb_imu_mag, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.cb_odom, 10)

        self.get_logger().info("GPS GUI node ready")

    def _emit_raw_heading(self, source, heading_deg):
        self.raw_heading_signal.emit(source, float(heading_deg) % 360.0)

    def cb_heading_raw(self, msg):
        self._has_compass_heading = True
        self._emit_raw_heading('game', msg.data)

    def cb_heading_cf(self, msg):
        self._has_compass_cf = True
        if not self._has_compass_heading:
            self._emit_raw_heading('game', msg.data)

    def cb_imu_raw(self, msg):
        if self._has_compass_heading or self._has_compass_cf:
            return
        q = msg.orientation
        if q.w == 1.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self._emit_raw_heading('game', 90.0 - math.degrees(yaw))

    def cb_heading_mag(self, msg):
        self._has_compass_mag = True
        self._emit_raw_heading('mag', msg.data)

    def cb_imu_mag(self, msg):
        if self._has_compass_mag:
            return
        q = msg.orientation
        if q.w == 1.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self._emit_raw_heading('mag', 90.0 - math.degrees(yaw))

    def cb_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.ekf_heading_signal.emit((90.0 - math.degrees(yaw)) % 360.0)

    def cb_raw(self, msg):
        if msg.latitude != 0.0:
            self.raw_pos_signal.emit(msg.latitude, msg.longitude)

    def cb_ekf(self, msg):
        if msg.latitude != 0.0:
            self.ekf_pos_signal.emit(msg.latitude, msg.longitude)


# =========================================================
# MAIN
# =========================================================
def main():
    rclpy.init()

    app = QApplication(sys.argv)
    window = GPSWindow()

    node = GPSNode()
    node.raw_pos_signal.connect(window.on_raw_pos)
    node.ekf_pos_signal.connect(window.on_ekf_pos)
    node.raw_heading_signal.connect(window.on_raw_heading)
    node.ekf_heading_signal.connect(window.on_ekf_heading)

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    window.show()
    app.exec_()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
