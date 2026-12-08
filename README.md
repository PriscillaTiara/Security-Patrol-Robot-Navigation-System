# Security Patrol Robot – Navigation System

ROS 2 localization system for a four-wheel differential-drive patrol robot. The system integrates GNSS and BNO08X IMU data, then uses an Extended Kalman Filter (EKF) for localization.

**Current status:** GNSS, IMU, wheel-encoder odometry, and EKF integration are included in the localization workflow. Autonomous navigation is still under development.

## Hardware

- MicroAir M10G GNSS module
- BNO08X IMU
- STM32 motor controller
- Four-wheel differential-drive platform
- Wheel encoders for wheel odometry

## Software

- Ubuntu 22.04
- ROS 2 Humble
- `robot_localization` (EKF)
- Python / `rclpy` sensor bridge
- Custom tracking GUI using PyQt5, Qt WebEngine, and Leaflet
- PlotJuggler for optional topic monitoring

> The project uses its own map GUI to compare Raw GPS and EKF tracking. RViz2 is not part of this workflow.

## 1. Prepare the ROS 2 workspace

Open the workspace containing `gps_pkg`:

```bash
source /opt/ros/humble/setup.bash
cd ~/gps_ws
```

Install dependencies and build:

```bash
rosdep install --from-paths src --ignore-src -r -y
sudo apt install ros-humble-robot-localization
colcon build --symlink-install
source install/setup.bash
```

## 2. Connect the STM32 through the W5500 Ethernet module

Use a LAN cable to connect the Ethernet port on the robot shield (W5500 Ethernet module) to the Ubuntu computer.

### 2.1 Configure the wired connection in Ubuntu

1. Open **Settings → Network → Wired**.
2. Open the wired connection settings (gear icon).
3. Open the **IPv4** tab and select **Manual**.
4. Add this computer address:

   | Setting | Value |
   |---|---|
   | Address | `192.168.0.28` |
   | Netmask | `255.255.255.0` |
   | Gateway | Leave blank |

5. Keep DNS as shown in the network setup (Automatic). DNS is not needed for this direct local-IP ping test.
6. Click **Apply**, then make sure the wired connection is enabled.

The computer's wired IP must be `192.168.0.28/24` for the setup described here. The W5500/STM32 side is expected at `192.168.0.50`.

### 2.2 Test the Ethernet connection

Open a terminal and run:

```bash
ping 192.168.0.50
```

Wait for repeated replies from `192.168.0.50`. A successful test should show replies continuously without `Destination Host Unreachable` or repeated timeouts. Press `Ctrl + C` to stop `ping` and check the packet-loss summary; for a healthy connection in this test, it should show `0% packet loss`.

If there are no replies, check the LAN cable, wired connection status, the computer's IPv4 address/netmask, and the IP configured on the W5500/STM32 side before continuing.

### 2.3 Start the read-serial program

After the ping test is stable, run the project's **read serial** program to start receiving the robot data. First, check the executable name registered by the ROS 2 package:

```bash
source /opt/ros/humble/setup.bash
cd ~/gps_ws
source install/setup.bash
ros2 pkg executables gps_pkg | grep -i serial
```

Run the executable shown by that command. For example, **only if** the listed executable is `readserial`, run:

```bash
ros2 run gps_pkg readserial
```

Keep this program running while checking the sensor topics in another terminal. The executable name above is an example; use the exact name printed by `ros2 pkg executables` if it differs.

## 3. Check the sensor data

With the read-serial program running, open another terminal and source the workspace:

```bash
source /opt/ros/humble/setup.bash
cd ~/gps_ws
source install/setup.bash
```

List the active topics and check the GPS and IMU data:

```bash
ros2 topic list
ros2 topic echo /gps/fix
ros2 topic echo /imu/data_raw
```

Use the topic names actually published by the current nodes if they differ. Confirm that messages are arriving before starting the EKF.

## 4. Start the EKF

Open another terminal and source the workspace:

```bash
source /opt/ros/humble/setup.bash
cd ~/gps_ws
source install/setup.bash
```

Launch the localization system:

```bash
ros2 launch gps_pkg custom_ekf.launch.py
```

The EKF settings are in `gps_pkg/config/ekf.yaml`. Confirm that the input topics and frame names match the topics and TF frames published by the running system.

## 5. Check the EKF output

In another terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/gps_ws
source install/setup.bash
ros2 topic info /odometry/filtered
ros2 topic echo /odometry/filtered
```

The expected message type is `nav_msgs/msg/Odometry`. The topic should publish while the EKF is running and receiving valid sensor data.

Wheel-encoder odometry is integrated into the localization workflow. Its source topic is referenced in the project as `/odom_roda`; confirm that it publishes `nav_msgs/msg/Odometry` and that the EKF configuration enables the correct fields and covariance for the data provided by the odometry node.

## 6. View and record the result

Use the project's custom PyQt5 + Leaflet map GUI to compare Raw GPS and EKF tracking. PlotJuggler can optionally be used to inspect topic values over time.

Record a test for later analysis:

```bash
ros2 bag record -o localization_test \
  /gps/fix \
  /imu/data_raw \
  /odometry/filtered
```

Add other topics only if they are published by the current setup. Keep generated bag folders out of the Git repository unless you intentionally include a small sample dataset.

## Notes

- Check the actual package executables and topic names with `ros2 pkg executables gps_pkg` and `ros2 topic list`.
- The wired-network values documented here are the project setup provided: Ubuntu `192.168.0.28/24`, target `192.168.0.50`.
- Use `custom_ekf.launch.py` to start the project EKF workflow. The EKF workflow is for localization monitoring and evaluation; it does not send motor commands.
- Wheel-encoder odometry is integrated into the project; verify its topic, message type, frame IDs, and covariance against the current implementation.
- Autonomous navigation remains under development.
