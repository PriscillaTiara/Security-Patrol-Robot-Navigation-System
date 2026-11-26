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
