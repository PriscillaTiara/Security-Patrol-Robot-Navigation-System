# ROS 2 Localization Workspace

This workspace receives STM32 telemetry over Ethernet/UDP, publishes GPS, IMU, and wheel-odometry topics, runs the custom Extended Kalman Filter (EKF), and displays the robot trajectory in the project's PyQt5 + Leaflet map GUI.

**Target environment:** Ubuntu 22.04 + ROS 2 Humble.

## How the data flows

1. The STM32 sends telemetry through W5500 to the Ubuntu computer.
2. `readserial` receives UDP telemetry on port `5001`. Despite its historical name, the node receives UDP packets, not USB serial data.
3. The bridge publishes GPS, BNO08X IMU, and wheel-encoder odometry topics.
4. `custom_ekf` fuses GPS position, IMU yaw/gyro, and wheel-odometry velocity.
5. `mappp` opens the custom map GUI for Raw GPS and EKF tracking.

## Main components

| File | Function |
|---|---|
| `gps_pkg/readserial.py` | Receives UDP telemetry; publishes GPS, IMU, and real wheel odometry |
| `gps_pkg/custom_ekf.py` | Custom Python EKF implementation |
| `gps_pkg/mappp.py` | PyQt5 + Qt WebEngine + Leaflet tracking GUI |
| `gps_pkg/odomdummy.py` | Simulated odometry source for separate test scenarios only |
| `launch/custom_ekf.launch.py` | Main launch file for the current localization workflow |
| `config/ekf.yaml` | Earlier robot_localization configuration; not loaded by the custom EKF launch |

Local Leaflet assets and offline map tiles are stored inside `gps_pkg/gps_pkg/`. Keep them with the package because the GUI uses local assets.

## Topics

| Topic | Message type | Role |
|---|---|---|
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | GNSS position |
| `/gps/hdop` | `std_msgs/msg/Float32` | GNSS HDOP |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | BNO08X acceleration, angular velocity, orientation |
| `/odom_roda` | `nav_msgs/msg/Odometry` | Wheel odometry calculated from four encoder counts |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | Custom EKF output |
| `/gps/filtered` | `sensor_msgs/msg/NavSatFix` | Filtered position converted back to latitude/longitude |
| `/ekf/heading` | `std_msgs/msg/Float64` | EKF heading |

## 1. Install dependencies

Make sure ROS 2 Humble is installed and sourced. Install the workspace tools and runtime dependencies:

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-numpy \
  python3-pyqt5 \
  python3-pyqt5.qtwebengine \
  ros-humble-tf2-ros
```

If rosdep has not been initialized on this computer, do this once:

```bash
sudo rosdep init
rosdep update
```

## 2. Build the workspace

Run from the repository root:

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select gps_pkg
source install/setup.bash
```

The `--symlink-install` option is useful during development because the package uses local Leaflet assets and map tiles.

## 3. Connect the STM32 through W5500 Ethernet

1. Connect a LAN cable from the Ethernet port on the robot shield's W5500 module to the Ubuntu computer.
2. Open **Settings → Network → Wired**.
3. Open the wired connection settings (gear icon).
4. In the **IPv4** tab, select **Manual** and enter:

| Setting | Value |
|---|---|
| Address | `192.168.0.28` |
| Netmask | `255.255.255.0` |
| Gateway | Leave blank for the direct cable connection |
| DNS | Automatic |

5. Apply the settings and make sure the Wired connection is enabled.

Test the connection in a terminal:

```bash
ping 192.168.0.50
```

Wait for repeated replies without timeouts or `Destination Host Unreachable`. Press `Ctrl+C` to stop ping and check the packet-loss summary. A healthy direct-link test should show `0% packet loss`.

If ping fails, check the LAN cable, Wired connection, PC IPv4 address, and STM32 IP in `firmware/stm32/Core/Inc/config.h`. Ping confirms IP reachability; it does not yet confirm that the UDP telemetry is parsed correctly.

## 4. Test the UDP bridge (optional, standalone)

After the ping test is stable, you can test telemetry reception before starting the EKF. Open a terminal and run:

```bash
source /opt/ros/humble/setup.bash
cd ~/Security-Patrol-Robot-Navigation-System/ros2_ws
source install/setup.bash
ros2 run gps_pkg readserial
```

Despite its name, `readserial` receives telemetry from the STM32 over UDP port `5001`; it does not read from a USB serial port. It publishes `/gps/fix`, `/imu/data_raw`, and `/odom_roda`. In another terminal, inspect those topics with the commands in the next section. Press `Ctrl+C` to stop this standalone test before launching the complete workflow.

The bridge periodically sends a neutral command packet to the STM32 so telemetry continues. If a non-zero joystick message arrives on `/joy`, it forwards the command to the motor controller. Keep `/joy` inactive during passive localization tests unless you intend to move the robot.

## 5. Start the complete localization workflow

Stop any standalone `readserial` process first. The main launch starts the bridge automatically together with the custom EKF and map GUI:

```bash
source /opt/ros/humble/setup.bash
cd ~/Security-Patrol-Robot-Navigation-System/ros2_ws
source install/setup.bash
ros2 launch gps_pkg custom_ekf.launch.py
```

This launch file starts the static sensor transforms, `readserial` (UDP telemetry bridge), `custom_ekf`, and `mappp` (tracking GUI). The GUI shows Raw GPS and EKF tracking; RViz2 is not required.

The launch argument `use_dummy` defaults to `false`. The normal workflow therefore uses real encoder telemetry from `readserial`, not `odomdummy.py`. The dummy node is for simulation/testing only.

**Do not start another `readserial` process while this launch is running.** It would compete for UDP port `5001`.

## 6. Check sensor and EKF topics

Open another terminal and source the workspace:

```bash
source /opt/ros/humble/setup.bash
cd <repository-path>/ros2_ws
source install/setup.bash
ros2 topic list
```

Check that data is arriving:

```bash
ros2 topic echo /gps/fix
ros2 topic echo /imu/data_raw
ros2 topic echo /odom_roda
ros2 topic echo /odometry/filtered
```

Expected message types are `NavSatFix`, `Imu`, `Odometry`, and `Odometry` respectively.

## 7. How the custom EKF uses the sensors

- **Wheel odometry:** supplies forward velocity for the prediction step.
- **BNO08X:** supplies gyro Z for heading prediction and orientation yaw for heading correction.
- **GNSS:** corrects the estimated local 2D position.

The wheel odometry is calculated in `readserial.py` from the four encoder counts. Current defaults are:

| Parameter | Default |
|---|---:|
| Wheel radius | `0.1365 m` |
| Track width | `0.53 m` |
| Encoder counts per wheel revolution | `537.6` |

These geometry and encoder-scale values must match the physical robot. An incorrect radius, track width, or counts-per-revolution value introduces odometry error, which also affects the EKF prediction.

The custom launch defaults to `pos_var=16.0`, `yaw_var=0.03`, and `predict_rate=20 Hz`. Measurement covariance controls how strongly the filter trusts each sensor; validate tuning changes on repeatable test paths instead of judging smoothness alone.

### Older EKF files

`launch/gps_ekf.launch.py` and `config/ekf.yaml` belong to an earlier `robot_localization` workflow. They are retained in the repository but are not loaded by `custom_ekf.launch.py`. The current documented command runs the Python implementation in `gps_pkg/custom_ekf.py`.

## 8. Record test data locally (optional)

```bash
ros2 bag record -o localization_test \
  /gps/fix \
  /imu/data_raw \
  /odom_roda \
  /odometry/filtered
```

ROS 2 bag recordings are local test artifacts. Do not commit generated `rosbag2_*` folders, `.db3`, `.mcap`, or `.bag` files.