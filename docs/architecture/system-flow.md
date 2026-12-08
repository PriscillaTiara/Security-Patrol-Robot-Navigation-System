# System data flow

```mermaid
flowchart LR
  GNSS[MicroAir M10G] --> STM[STM32F407]
  IMU[BNO08X] --> STM
  ENC[Four encoders] --> STM
  STM <-->|W5500 / UDP| PC[Ubuntu PC]
  PC --> BR[readserial]
  BR --> GPS[/gps/fix]
  BR --> IM[/imu/data_raw]
  BR --> OD[/odom_roda]
  GPS --> EKF[custom_ekf]
  IM --> EKF
  OD --> EKF
  EKF --> FILTER[/odometry/filtered]
  EKF --> MAP[mappp GUI]
```

## Processing stages

1. STM32F407 reads GNSS over UART4, BNO08X over I2C2, and four wheel encoders.
2. The W5500 interface exchanges command and telemetry packets with the Ubuntu computer over UDP.
3. ROS 2 `readserial` validates telemetry packets, converts the sensor data to ROS messages, and calculates wheel odometry from encoder count changes.
4. `custom_ekf` predicts motion using forward velocity from `/odom_roda` and yaw rate from `/imu/data_raw`; GNSS position and IMU orientation are used for measurement corrections.
5. `mappp` provides the project's PyQt5/Leaflet map interface for viewing Raw GPS and EKF tracking.

## Why the measurements matter

- GNSS provides an absolute position reference but can vary with satellite geometry and reception conditions.
- IMU angular velocity and orientation provide short-term heading information; the yaw convention and offset must be calibrated to the robot's mounting orientation.
- Wheel encoders estimate movement between GNSS updates. Incorrect wheel radius, track width, encoder scale, or wheel slip can introduce drift.
- EKF covariance settings determine how strongly the estimate trusts each measurement. Compare repeatable test runs before changing them.

The diagram describes the current source-code flow. It is a localization and monitoring pipeline, not an autonomous path-planning or navigation stack.