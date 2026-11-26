# Security Patrol Robot Navigation System - mipam polbat

This repository contains the embedded firmware workspace and ROS 2 package for an outdoor security patrol robot navigation and localization system.

## Repository Structure

```text
Security-Patrol-Robot-Navigation-System/
├── .gitignore
├── README.md
├── Patrol_STM32CUBEIDE/     # STM32CubeIDE firmware workspace & project files
└── ros2_gps/                # ROS 2 workspace
    └── src/
        └── gps_pkg/         # ROS 2 Python package for GPS, IMU/EKF, odometry & map visualization

```

## Subsystems Overview

### 1. STM32CubeIDE Firmware (`Patrol_STM32CUBEIDE/`)

* READ READ ME INSIDE PATROLL-STM32CUBEIDE FOLDER! * 

### 2. ROS 2 Navigation & Localization Package (`ros2_gps/src/gps_pkg/`)

* Built with **ROS 2 Humble** (`ament_python`).
* Includes modules and scripts for:
* Custom Extended Kalman Filter (`custom_ekf.py`) and filtering/heading utilities (`maf.py`, `quaternion.py`, `heading.py`, `heading_tilt.py`, `filter.py`)
* Serial & sensor stream handling (`readserial.py`, `serial_splitter.py`, `odomdummy.py`)
* Offline map rendering and trajectory visualization using **Leaflet**, local map tiles (`tiles/`), and evaluation plots (`hasil_banding/` with `metrik.csv`, `trajektori.png`, and `waktu.png`)


* Build directories (`build/`, `install/`, `log/`) and Python bytecode caches (`__pycache__/`, `*.pyc`) are excluded via `.gitignore`.

## Getting Started

### Build the ROS 2 Workspace

```bash
cd ~/Security-Patrol-Robot-Navigation-System/ros2_gps
colcon build
source install/setup.bash

```

### Open the STM32 Project

1. Launch **STM32CubeIDE**.
2. Open or import the project located under `Patrol_STM32CUBEIDE/`.
3. Configure your debug probe (e.g., ST-LINK) and build/flash the firmware to the target board.

## Updating the Repository

```bash
cd ~/Security-Patrol-Robot-Navigation-System
git add .
git commit -m "update project files"
git push

```

---

### How to Add It to Your Repository

Save the markdown above as `README.md` inside `~/Security-Patrol-Robot-Navigation-System/README.md`, then run:

```bash
cd ~/Security-Patrol-Robot-Navigation-System
git add README.md
git commit -m "docs: add README.md"
git push

```

If you want to add specific ROS 2 launch commands or exact node names from `setup.py`, let me know and I will update it.
