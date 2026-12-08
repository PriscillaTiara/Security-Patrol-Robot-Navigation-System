# Firmware

This folder contains the robot's embedded controller project.

- [STM32 firmware](stm32/README.md) — STM32F407 motor/encoder handling, GNSS and BNO08X acquisition, plus W5500 UDP communication.
- The host-side keyboard/joystick controller is kept in [tools/pc_controller](../tools/pc_controller/README.md).

The firmware exchanges commands and telemetry with the Ubuntu computer over Ethernet/UDP. See the [communication guide](../docs/communication/ethernet-udp.md) for the network setup.