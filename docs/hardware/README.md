# Hardware connections

This guide lists the main components and the firmware pin assignments that are present in the current repository.

| Component | Role | Interface / connection |
|---|---|---|
| STM32F407VGTx | Embedded controller and motor control | Main controller |
| W5500 Ethernet module | PC communication | SPI1: PB3/PB4/PB5; CS PA15; reset PB7 |
| BNO08X | Accelerometer, gyroscope, and rotation-vector data | I2C2: PB10 SCL, PB11 SDA |
| MicroAir M10G | GNSS position and fix data | UART4: PC11 RX, PC10 TX |
| Wheel encoders | Four wheel pulse counts for RPM and odometry | FL/FR hardware timers; RL/RR EXTI quadrature |

## Encoder arrangement

The firmware orders wheel data as FL, RL, FR, RR. FL and FR use hardware timer encoder mode; RL and RR use software quadrature decoding through GPIO EXTI. The inversion flags and counts-per-revolution are defined in `firmware/stm32/Core/Inc/config.h`.

## Calibration and geometry

The ROS 2 bridge currently defaults to a wheel radius of 0.1365 m, track width of 0.53 m, and 537.6 encoder counts per wheel revolution. These are configuration values, not universal values. Confirm them against the actual wheel, gearbox, encoder, and axle measurements before using odometry for quantitative evaluation.

## Safety

Keep the robot lifted or mechanically restrained during first motor tests. Verify motor direction and encoder polarity one wheel at a time, then test at low speed in a clear area. The firmware includes command-timeout and IMU tilt/impact protections, but they do not replace a physical emergency-stop procedure.