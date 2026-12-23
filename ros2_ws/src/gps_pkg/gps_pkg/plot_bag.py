"""
plot_bag.py - gambar jalur GPS mentah (MERAH, titik) dan hasil EKF (HIJAU, garis) dari rosbag.

Fitur:
  - HTML interaktif dengan pilihan Peta Satelit (Google Satellite Hybrid, Esri, OSM)
  - Export KML untuk dibuka langsung di Google Earth (Satelit 3D)
  - Export PNG untuk dimasukkan ke laporan TA / Sempro

Cara pakai:
    source /opt/ros/humble/setup.bash
    cd ~/gps_ws/src/gps_pkg/gps_pkg
    python3 plot_bag.py ~/bags/keliling_kampus

Hasil (muncul di folder yang sama dengan script ini):
    hasil_jalur.html  -> buka di browser (bisa pilih Satelit Google / Esri / OSM)
    hasil_jalur.kml   -> drag & drop ke Google Earth (earth.google.com atau Google Earth Pro)
    hasil_jalur.png   -> grafik jalur dalam meter, buat laporan
"""
import os
import sys
import json
import math

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

TOPIK_RAW = "/gps/fix"        # GPS mentah
TOPIK_EKF = "/gps/filtered"   # hasil EKF

FOLDER = os.path.dirname(os.path.realpath(__file__))


# ---------- 1. Baca bag ----------
def baca_bag(path_bag):
    files = os.listdir(path_bag)
    storage = "mcap" if any(f.endswith(".mcap") for f in files) else "sqlite3"

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path_bag, storage_id=storage),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIK_RAW, TOPIK_EKF]))

    jalur = {TOPIK_RAW: [], TOPIK_EKF: []}
    while reader.has_next():
        topik, data, _ = reader.read_next()
        msg = deserialize_message(data, NavSatFix)
        if msg.latitude == 0.0 or msg.status.status < 0:
            continue  # buang data kosong / tanpa fix
        jalur[topik].append((msg.latitude, msg.longitude))
    return jalur[TOPIK_RAW], jalur[TOPIK_EKF]


# ---------- 2. Gambar PNG (dalam meter) ----------
def ke_meter(titik, lat0, lon0):
    xs = [(lon - lon0) * 111320.0 * math.cos(math.radians(lat0)) for _, lon in titik]
    ys = [(lat - lat0) * 110574.0 for lat, _ in titik]
    return xs, ys


def buat_png(raw, ekf, out):
    lat0, lon0 = raw[0]  # titik awal GPS jadi (0, 0)
    plt.figure(figsize=(8, 8))
    if raw:
        x, y = ke_meter(raw, lat0, lon0)
        plt.plot(x, y, "r.", ms=4, label="GPS mentah")
    if ekf:
        x, y = ke_meter(ekf, lat0, lon0)
        plt.plot(x, y, "g-", lw=2, label="EKF")
    plt.plot(0, 0, "ko", label="Start")
    plt.axis("equal")
    plt.grid(True, alpha=0.3)
    plt.xlabel("Timur (meter)")
    plt.ylabel("Utara (meter)")
    plt.title("Jalur Robot RE-054: GPS mentah vs EKF")
    plt.legend()
    plt.savefig(out, dpi=150, bbox_inches="tight")
    print(f"PNG tersimpan : {out}")


# ---------- 3. Gambar HTML (Satelit Google & Esri + Kontrol Layer) ----------
def buat_html(raw, ekf, out):
    html = f"""<!DOCTYPE html>
<html><head><meta charset="utf-8"/>
<title>Hasil Jalur Robot RE-054 (Satellite View)</title>
<link rel="stylesheet" href="leaflet/leaflet.css"/>
<script src="leaflet/leaflet.js"></script>
<style>
html, body {{ margin:0; height:100%; }}
#map {{ height:100%; }}
.info-box {{
  background: rgba(255, 255, 255, 0.9);
  padding: 8px 14px;
  font: 13px/1.5 sans-serif;
  border-radius: 6px;
  box-shadow: 0 2px 6px rgba(0,0,0,0.3);
}}
</style></head>
<body><div id="map"></div>
<script>
var raw = {json.dumps(raw)};
var ekf = {json.dumps(ekf)};

// Layer Peta Satelit & Standar
var googleHybrid = L.tileLayer('https://mt1.google.com/vt/lyrs=y&x={{x}}&y={{y}}&z={{z}}', {{
  maxZoom: 22,
  attribution: '&copy; Google Satellite'
}});

var googleSat = L.tileLayer('https://mt1.google.com/vt/lyrs=s&x={{x}}&y={{y}}&z={{z}}', {{
  maxZoom: 22,
  attribution: '&copy; Google Satellite'
}});

var esriSat = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{{z}}/{{y}}/{{x}}', {{
  maxZoom: 19,
  attribution: '&copy; Esri World Imagery'
}});

var osmMap = L.tileLayer('tiles/{{z}}/{{x}}/{{y}}.png', {{
  minZoom: 15, maxZoom: 19, maxNativeZoom: 18,
  attribution: '&copy; OpenStreetMap'
}});

// Inisialisasi Peta (Default ke Google Satelit Hybrid)
var map = L.map('map', {{
  minZoom: 14,
  maxZoom: 22,
  layers: [googleHybrid]
}});

var baseMaps = {{
  "🛰️ Satelit Google (Hybrid)": googleHybrid,
  "🛰️ Satelit Google (Murni)": googleSat,
  "🌍 Satelit Esri": esriSat,
  "🗺️ OpenStreetMap (Peta Jalan)": osmMap
}};

// Layer Garis Trajectory
var layerRaw = L.layerGroup();
var layerEkf = L.layerGroup();

// GPS mentah: titik per titik
raw.forEach(function(p) {{
  L.circleMarker(p, {{ radius: 3, color: '#ff3333', weight: 1, fillColor: '#ff0000', fillOpacity: 0.8 }}).addTo(layerRaw);
}});

// EKF: garis hijau mulus
if (ekf.length > 0) {{
  L.polyline(ekf, {{ color: '#00e600', weight: 4, opacity: 0.95 }}).addTo(layerEkf);
}}

layerRaw.addTo(map);
layerEkf.addTo(map);

var overlayMaps = {{
  "<b style='color:red'>&#9679; Raw GPS (Merah)</b>": layerRaw,
  "<b style='color:#00e600'>&#9644; EKF Filtered (Hijau)</b>": layerEkf
}};

// Kontrol Pilihan Layer di Pojok Kanan Atas
L.control.layers(baseMaps, overlayMaps, {{ collapsed: false, position: 'topright' }}).addTo(map);

// Marker Start & Finish
if (raw.length) {{
  L.circleMarker(raw[0], {{ radius: 8, color: '#ffffff', weight: 2, fillColor: '#000000', fillOpacity: 1 }}).addTo(map).bindTooltip('🚩 Start', {{permanent: true, direction: 'top'}});
  var lastPt = ekf.length ? ekf[ekf.length-1] : raw[raw.length-1];
  L.circleMarker(lastPt, {{ radius: 8, color: '#ffffff', weight: 2, fillColor: '#0066ff', fillOpacity: 1 }}).addTo(map).bindTooltip('🏁 Finish', {{permanent: true, direction: 'bottom'}});
  map.fitBounds(L.latLngBounds(raw), {{ padding: [40, 40] }});
}}

// Box Info
var info = L.control({{ position: 'bottomleft' }});
info.onAdd = function() {{
  var d = L.DomUtil.create('div', 'info-box');
  d.innerHTML = '<b>Security Patrol Robot RE-054</b><br>' +
                'Titik Raw GPS: ' + raw.length + '<br>' +
                'Titik EKF: ' + ekf.length;
  return d;
}};
info.addTo(map);
</script></body></html>"""
    with open(out, "w") as f:
        f.write(html)
    print(f"HTML tersimpan: {out}  (Peta Satelit aktif!)")


# ---------- 4. Export KML (Bisa dibuka di Google Earth) ----------
def buat_kml(raw, ekf, out):
    coords_raw = "\n".join(f"            {lon},{lat},0" for lat, lon in raw)
    coords_ekf = "\n".join(f"            {lon},{lat},0" for lat, lon in ekf)

    kml = f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>Trajectory Robot RE-054</name>
    <description>Perbandingan Jalur Raw GPS vs EKF Filtered</description>

    <!-- Style Garis Merah untuk Raw GPS -->
    <Style id="rawGpsStyle">
      <LineStyle>
        <color>ff0000ff</color> <!-- Merah format AABBGGRR -->
        <width>2</width>
      </LineStyle>
    </Style>

    <!-- Style Garis Hijau untuk EKF -->
    <Style id="ekfStyle">
      <LineStyle>
        <color>ff00ff00</color> <!-- Hijau format AABBGGRR -->
        <width>4</width>
      </LineStyle>
    </Style>

    <Placemark>
      <name>Raw GPS (Merah)</name>
      <styleUrl>#rawGpsStyle</styleUrl>
      <LineString>
        <tessellate>1</tessellate>
        <coordinates>
{coords_raw}
        </coordinates>
      </LineString>
    </Placemark>

    <Placemark>
      <name>EKF Filtered (Hijau)</name>
      <styleUrl>#ekfStyle</styleUrl>
      <LineString>
        <tessellate>1</tessellate>
        <coordinates>
{coords_ekf}
        </coordinates>
      </LineString>
    </Placemark>
  </Document>
</kml>
"""
    with open(out, "w") as f:
        f.write(kml)
    print(f"KML tersimpan : {out}  (bisa langsung di-drag ke Google Earth!)")


def main():
    if len(sys.argv) < 2:
        sys.exit("Cara pakai: python3 plot_bag.py <folder_bag>")
    path_bag = os.path.expanduser(sys.argv[1])

    raw, ekf = baca_bag(path_bag)
    print(f"Titik GPS mentah: {len(raw)} | Titik EKF: {len(ekf)}")
    if not raw:
        sys.exit("Tidak ada data /gps/fix di bag ini.")

    buat_png(raw, ekf, os.path.join(FOLDER, "hasil_jalur.png"))
    buat_html(raw, ekf, os.path.join(FOLDER, "hasil_jalur.html"))
    buat_kml(raw, ekf, os.path.join(FOLDER, "hasil_jalur.kml"))


if __name__ == "__main__":
    main()
