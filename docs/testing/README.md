# Testing and result interpretation

Use a staged test sequence so a network, sensor, odometry, or filter problem can be isolated.

## 1. Network

- Confirm the Ubuntu Wired profile is set to `192.168.0.28/24`.
- Ping `192.168.0.50` and confirm stable replies.
- Start only one UDP telemetry client: ROS 2 `readserial` or the PC controller.

## 2. Sensor telemetry

With `custom_ekf.launch.py` running, inspect:

```bash
ros2 topic echo /gps/fix
ros2 topic echo /imu/data_raw
```

Check that GNSS fix data updates and IMU messages continue arriving. The GNSS publisher only publishes valid 3D fixes; the IMU publisher requires the BNO08X-valid flag in the telemetry packet.

## 3. Wheel odometry

```bash
ros2 topic echo /odom_roda
```

Check that the encoder values change when the wheels rotate and that the published forward velocity has the expected sign. Verify wheel radius, track width, encoder counts-per-revolution, and encoder inversion before interpreting distance or heading.

## 4. EKF output

```bash
ros2 topic echo /odometry/filtered
ros2 topic echo /gps/filtered
```

Compare the Raw GPS path and EKF path in the custom map GUI. A smoother path is not automatically a more accurate path; use repeatable routes or a reference measurement to evaluate position error and drift.

## 5. Record a test locally

```bash
ros2 bag record -o localization_test \
  /gps/fix \
  /imu/data_raw \
  /odom_roda \
  /odometry/filtered
```

Bag files are local test artifacts and should not be committed to GitHub. The repository `.gitignore` excludes common ROS 2 bag formats and generated workspace folders.

## Existing evaluation artifacts

The package currently contains `hasil_banding/metrik.csv`, `trajektori.png`, and `waktu.png`. These can be used as the starting point for documenting the test method and interpreting the recorded comparison. Keep the test conditions and metrics alongside any future result screenshots.