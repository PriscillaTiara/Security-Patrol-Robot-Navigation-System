# Host-side tools

Utilities that run on the Ubuntu/Windows computer.

- [PC controller](pc_controller/README.md) — optional keyboard/joystick program for manual drive testing over UDP.

The PC controller and the ROS 2 `readserial` bridge both receive STM32 telemetry on UDP port `5001`. Do not run them simultaneously.