# STM32 Firmware

This STM32CubeIDE project is the robot's embedded controller. It handles the four-wheel drive, reads onboard sensors, counts wheel encoder pulses, and exchanges data with the Ubuntu computer through the W5500 Ethernet module.

## Main functions

- Reads MicroAir M10G GNSS data using UBX-NAV-PVT over UART4.
- Reads BNO08X accelerometer, gyroscope, and rotation-vector data over I2C2.
- Counts four wheel encoders and estimates wheel RPM.
- Runs closed-loop RPM control for the four drive motors.
- Sends GNSS, IMU, encoder, and status telemetry through W5500 UDP.
- Receives manual drive commands over UDP and stops the motors when commands time out or the Ethernet link is lost.

The firmware is currently used for manual drive/control and telemetry. Localization and the custom EKF run on the ROS 2 computer; the EKF does not generate motor commands.

## Project layout

```text
stm32/
├── Core/           # Application, hardware configuration, sensors, motor, encoder, network
├── Drivers/        # STM32 HAL and CMSIS
├── Middlewares/    # W5500 ioLibrary and USB device library
├── USB_DEVICE/
├── Patrol.ioc      # CubeMX configuration
└── .project        # STM32CubeIDE project
```

## Important source files

| File | Purpose |
|---|---|
| `Core/Src/app.cpp` | Main application loop, motor control, sensor sampling, telemetry |
| `Core/Src/net.cpp` | W5500 initialization and UDP communication |
| `Core/Src/gps.cpp` | GNSS UBX parser |
| `Core/Src/bno08x.cpp` | BNO08X driver |
| `Core/Src/encoder.cpp` | Hardware/software quadrature encoder counting |
| `Core/Inc/config.h` | Network, motor, encoder, and sensor parameters |
| `Core/Inc/protocol.h` | Command and telemetry packet definitions |

## Hardware connections

| Module | STM32 connection |
|---|---|
| W5500 SCK / MISO / MOSI | PB3 / PB4 / PB5 (SPI1) |
| W5500 CS / Reset | PA15 / PB7 |
| BNO08X SCL / SDA | PB10 / PB11 (I2C2) |
| MicroAir M10G TX/RX | UART4: PC11 RX / PC10 TX |

Connect the W5500 module on the robot shield to the Ubuntu computer with a LAN cable. The encoder implementation uses hardware timer mode for FL and FR, and software quadrature/EXTI counting for RL and RR.

## Ethernet and UDP configuration

The current settings are defined in `Core/Inc/config.h`:

| Setting | Value |
|---|---|
| STM32 / W5500 IP | `192.168.0.50` |
| Ubuntu PC IP | `192.168.0.28` |
| Subnet mask | `255.255.255.0` |
| Command port (PC → STM32) | UDP `5000` |
| Telemetry port (STM32 → PC) | UDP `5001` |

For the Ubuntu Wired connection and ping test, follow the [Ethernet and UDP guide](../../docs/communication/ethernet-udp.md).

## Build and flash

1. Install STM32CubeIDE (the existing project notes use version 1.19).
2. In STM32CubeIDE, choose **File → Import → General → Existing Projects into Workspace**.
3. Select this `firmware/stm32` folder and complete the import.
4. Build the project with **Project → Build Project** or `Ctrl+B`.
5. Connect the board through ST-LINK, start Debug, and press Resume to run the firmware.

Open `Patrol.ioc` when inspecting the CubeMX configuration. Avoid regenerating CubeMX code unless the user-code sections and project configuration have been checked.

## Runtime and safety notes

- The firmware accepts manual linear/angular commands over UDP.
- The command timeout is configured as `500 ms`; if commands stop arriving, the firmware stops the motors.
- The application monitors the Ethernet link and includes IMU-based tilt/impact safety logic.
- The motor RPM control loop runs at the interval configured by `PID_PERIOD_MS`.
- Telemetry is sent every `50 ms` (20 Hz) using the current `TELEM_PERIOD_MS` setting.

For the localization workflow, continue to the [ROS 2 guide](../../ros2_ws/README.md). Do not run the PC controller and ROS 2 `readserial` at the same time: both use the PC's UDP telemetry port `5001`.