<div align="center">

# `ros2_gps` — Autonomous Patrol Localization & Mapping Workspace

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)

**Multi-sensor EKF localization, serial telemetry acquisition, and offline Leaflet trajectory visualization for an outdoor 4WD security patrol robot.**

</div>

---

## Workspace Structure

```text
ros2_gps/
└── src/
    └── gps_pkg/
        ├── package.xml
        ├── setup.py
        ├── setup.cfg
        ├── resource/
        │   └── gps_pkg
        ├── test/
        ├── leaflet/
        │   └── leaflet.css
        └── gps_pkg/
            ├── custom_ekf.py      # Custom Extended Kalman Filter implementation
            ├── readserial.py      # Serial data acquisition from microcontroller/sensors
            ├── odomdummy.py       # Odometry publisher node (/odom_roda)
            ├── mappp.py           # Offline Leaflet map & trajectory visualization GUI
            ├── leaflet/           # Local Leaflet JS/CSS assets
            ├── tiles/             # Offline map tiles (zoom levels 15–19)
            └── hasil_banding/     # Evaluation results (metrik.csv, trajektori.png, waktu.png)

```

## Core Modules (`gps_pkg`)

| Module | Role | Description |
| --- | --- | --- |
| **`custom_ekf.py`** | Sensor Fusion | Extended Kalman Filter (EKF) for fusing GNSS, IMU, and odometry states. |
| **`readserial.py`** | Telemetry Bridge | Reads and parses incoming serial data streams from the embedded microcontroller. |
| **`odomdummy.py`** | Odometry Node | Publishes wheel odometry (`/odom_roda`) for localization testing and validation. |
| **`mappp.py`** | Visualization GUI | Renders real-time and recorded robot trajectories over offline Leaflet map tiles. |

## Build & Setup

```bash
cd ~/Security-Patrol-Robot-Navigation-System/ros2_gps
colcon build --packages-select gps_pkg
source install/setup.bash

```

## Evaluation Artifacts

* **`hasil_banding/metrik.csv`** — Quantitative localization error and performance metrics.
* **`hasil_banding/trajektori.png`** — Trajectory comparison plot across raw and filtered estimates.
* **`hasil_banding/waktu.png`** — Time-series evaluation plot.

```

Kalau mau langsung timpa dan push lewat terminal Ubuntu:

```bash
cat << 'EOF' > ~/Security-Patrol-Robot-Navigation-System/ros2_gps/README.md
<div align="center">

# `ros2_gps` — Autonomous Patrol Localization & Mapping Workspace

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)

**Multi-sensor EKF localization, serial telemetry acquisition, and offline Leaflet trajectory visualization for an outdoor 4WD security patrol robot.**

</div>

---

## Workspace Structure

```text
ros2_gps/
└── src/
    └── gps_pkg/
        ├── package.xml
        ├── setup.py
        ├── setup.cfg
        ├── resource/
        │   └── gps_pkg
        ├── test/
        ├── leaflet/
        │   └── leaflet.css
        └── gps_pkg/
            ├── custom_ekf.py      # Custom Extended Kalman Filter implementation
            ├── readserial.py      # Serial data acquisition from microcontroller/sensors
            ├── odomdummy.py       # Odometry publisher node (/odom_roda)
            ├── mappp.py           # Offline Leaflet map & trajectory visualization GUI
            ├── leaflet/           # Local Leaflet JS/CSS assets
            ├── tiles/             # Offline map tiles (zoom levels 15–19)
            └── hasil_banding/     # Evaluation results (metrik.csv, trajektori.png, waktu.png)

```

## Core Modules (`gps_pkg`)

| Module | Role | Description |
| --- | --- | --- |
| **`custom_ekf.py`** | Sensor Fusion | Extended Kalman Filter (EKF) for fusing GNSS, IMU, and odometry states. |
| **`readserial.py`** | Telemetry Bridge | Reads and parses incoming serial data streams from the embedded microcontroller. |
| **`odomdummy.py`** | Odometry Node | Publishes wheel odometry (`/odom_roda`) for localization testing and validation. |
| **`mappp.py`** | Visualization GUI | Renders real-time and recorded robot trajectories over offline Leaflet map tiles. |

## Build & Setup

```bash
cd ~/Security-Patrol-Robot-Navigation-System/ros2_gps
colcon build --packages-select gps_pkg
source install/setup.bash

```

## Evaluation Artifacts

* **`hasil_banding/metrik.csv`** — Quantitative localization error and performance metrics.
* **`hasil_banding/trajektori.png`** — Trajectory comparison plot across raw and filtered estimates.
* **`hasil_banding/waktu.png`** — Time-series evaluation plot.
EOF
cd ~/Security-Patrol-Robot-Navigation-System && git add ros2_gps/README.md && git commit -m "docs: polish ros2_gps README header and layout" && git push

```

```
