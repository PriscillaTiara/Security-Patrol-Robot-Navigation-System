# Security Patrol Robot — Navigation System

A four-wheel differential-drive patrol robot project focused on embedded control, sensor acquisition, and localization using ROS 2.

The repository is organized into the STM32 firmware, a host-side PC controller, and the ROS 2 localization workspace.

## System overview

```mermaid
flowchart LR
  GNSS["MicroAir M10G"] --> MCU["STM32F407"]
  IMU["BNO08X"] --> MCU
  ENC["Four wheel encoders"] --> MCU
  MCU <-->|"W5500 Ethernet / UDP"| PC["Ubuntu PC"]
  PC --> BR["ROS 2 readserial"]
  BR --> TOPICS["/gps/fix · /imu/data_raw · /odom_roda"]
  TOPICS --> EKF["Custom EKF"]
  EKF --> OUT["/odometry/filtered · /gps/filtered"]
  OUT --> GUI["PyQt5 + Leaflet GUI"]
```

## Main parts

- **STM32 firmware:** reads GNSS and IMU data, counts wheel encoders, controls the four drive motors, and exchanges command/telemetry packets through W5500 UDP.
- **PC controller:** optional keyboard/joystick application for manual drive testing. It is a separate UDP client from the ROS 2 bridge.
- **ROS 2 workspace:** receives STM32 telemetry, publishes GPS/IMU/wheel-odometry topics, runs the custom EKF, and opens the tracking map GUI.

## Hardware

- STM32F407VGTx
- W5500 Ethernet module on the robot shield
- MicroAir M10G GNSS module
- BNO08X IMU
- Four-wheel differential drive with wheel encoders

## Repository structure

| Folder | Description |
|---|---|
| `firmware/stm32/` | STM32CubeIDE firmware and its guide |
| `tools/pc_controller/` | PC keyboard/joystick controller and guide |
| `ros2_ws/` | ROS 2 Humble workspace and localization guide |
| `docs/` | Architecture, hardware, communication, and testing notes |
| `media/` | Place for project photos and additional results |

## Documentation

- [STM32 firmware](firmware/stm32/README.md)
- [PC controller](tools/pc_controller/README.md)
- [ROS 2 workspace](ros2_ws/README.md)
- [System data flow](docs/architecture/system-flow.md)
- [Hardware connections](docs/hardware/README.md)
- [Ethernet and UDP](docs/communication/ethernet-udp.md)
- [Testing notes](docs/testing/README.md)

## Development status

The repository contains the embedded control and telemetry firmware, GNSS/IMU acquisition, wheel-encoder odometry, custom EKF localization, and map visualization. Autonomous navigation is still under development.

The current localization workflow uses `custom_ekf.launch.py`. The main README is an overview; setup and usage instructions are kept in the STM32 and ROS 2 guides.

ROS 2 bag recordings are local test data and are not stored in this repository. The project uses its own PyQt5 + Leaflet map GUI; RViz2 is not part of the documented workflow.
