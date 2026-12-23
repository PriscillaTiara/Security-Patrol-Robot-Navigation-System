import math, os, time, requests

# Bounding box sekitar Polibatam (center 1.118489, 104.048447), ±~900 m
LAT_MIN, LAT_MAX = 1.110, 1.127
LON_MIN, LON_MAX = 104.040, 104.057
ZOOMS = range(15, 20)          # 15..19
BASE = os.path.dirname(os.path.abspath(__file__))
HDR = {"User-Agent": "RE054-PatrolRobot-Polibatam/1.0 (kontak: pomipopurin@gmail.com)"}

def deg2num(lat, lon, z):
    n = 2 ** z
    x = int((lon + 180) / 360 * n)
    y = int((1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n)
    return x, y

# Leaflet lokal
os.makedirs(f"{BASE}/leaflet", exist_ok=True)
for f in ["leaflet.js", "leaflet.css"]:
    r = requests.get(f"https://unpkg.com/leaflet@1.9.4/dist/{f}", headers=HDR)
    open(f"{BASE}/leaflet/{f}", "wb").write(r.content)

# Tiles
for z in ZOOMS:
    x0, y1 = deg2num(LAT_MIN, LON_MIN, z)
    x1, y0 = deg2num(LAT_MAX, LON_MAX, z)
    for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
            path = f"{BASE}/tiles/{z}/{x}/{y}.png"
            if os.path.exists(path):
                continue
            os.makedirs(os.path.dirname(path), exist_ok=True)
            r = requests.get(f"https://tile.openstreetmap.org/{z}/{x}/{y}.png",
                             headers=HDR, timeout=15)
            if r.status_code == 200 and r.headers.get("Content-Type", "").startswith("image") and len(r.content) != 6987:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                open(path, "wb").write(r.content)
            else:
                print("gagal", z, x, y, r.status_code, len(r.content))
print("done")