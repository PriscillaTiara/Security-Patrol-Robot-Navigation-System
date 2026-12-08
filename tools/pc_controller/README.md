# PC Controller

A C++ host application for manual robot control. It reads keyboard or joystick input and sends command packets to the STM32 over UDP. It can also display wheel RPM and sensor telemetry in the terminal.

## Network settings

| Setting | Value |
|---|---|
| PC IP | `192.168.0.28/24` |
| STM32 IP | `192.168.0.50` |
| Command destination | UDP `5000` |
| Telemetry receive port | UDP `5001` |

Connect the PC to the robot's W5500 Ethernet port with a LAN cable. Configure the Ubuntu Wired connection and verify reachability using the [Ethernet guide](../../docs/communication/ethernet-udp.md).

## Build on Ubuntu

Run these commands from this folder:

```bash
sudo apt update
sudo apt install -y build-essential
make
./pc_controller
```

The `build_linux.sh` script is also provided. A Windows build script is included as `build_msvc.bat`; see the original project notes for the MinGW/MSVC setup.

## Controls

- `W` / `S`: forward / reverse
- `A` / `D`: turn left / right
- Joystick: left stick by default
- `Space` or `X`: stop
- `ESC`, `q`, or `Ctrl+C`: exit and stop the motors
- Keys `1`–`8`: single motor-channel diagnostic mode

The source code is under `src/`. Keep `src/protocol.h` compatible with `firmware/stm32/Core/Inc/protocol.h` because both sides exchange the same packet format.

## Important

Use this utility only for controlled manual-drive testing with a clear area and an accessible stop method.

**Do not run `./pc_controller` together with the ROS 2 `readserial` node.** Both listen for STM32 telemetry on UDP port `5001`; running both can cause a port conflict and lost telemetry.