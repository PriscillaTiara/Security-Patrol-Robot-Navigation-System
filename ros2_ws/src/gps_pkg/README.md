# gps_pkg

This ROS 2 Python package contains the project's telemetry bridge, wheel-odometry calculation, custom EKF node, and tracking GUI.

| File | Role |
|---|---|
| `readserial.py` | Receives STM32 UDP telemetry and publishes GPS, IMU, and encoder odometry |
| `custom_ekf.py` | Fuses GNSS position, IMU heading/gyro, and wheel-odometry velocity |
| `mappp.py` | PyQt5 + Leaflet map GUI for tracking |
| `odomdummy.py` | Simulated odometry for test scenarios; not used by default |

For package installation, Ethernet setup, launch instructions, topics, and EKF explanation, see the [ROS 2 workspace guide](../../README.md).

Current launch command:

```bash
ros2 launch gps_pkg custom_ekf.launch.py
```