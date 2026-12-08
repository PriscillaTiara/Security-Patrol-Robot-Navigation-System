# Ethernet and UDP communication

The robot shield's W5500 Ethernet module connects to the Ubuntu computer using a LAN cable. STM32 firmware configures the W5500 with a static IP and communicates using UDP.

## Network settings

| Device / setting | Value |
|---|---|
| Ubuntu wired IPv4 | `192.168.0.28` |
| STM32 / W5500 IPv4 | `192.168.0.50` |
| Subnet mask | `255.255.255.0` |
| UDP command port (PC → STM32) | `5000` |
| UDP telemetry port (STM32 → PC) | `5001` |

These values are defined in `firmware/stm32/Core/Inc/config.h` and the host-side ROS 2 bridge defaults.

## Configure Ubuntu Wired connection

1. Connect the LAN cable from the W5500 Ethernet port on the robot shield to the Ubuntu computer.
2. Open **Settings → Network → Wired**.
3. Open the connection settings using the gear icon.
4. Open **IPv4**, select **Manual**, and enter:

| Field | Value |
|---|---|
| Address | `192.168.0.28` |
| Netmask | `255.255.255.0` |
| Gateway | Leave blank for the direct cable link |
| DNS | Automatic |

5. Apply the changes and ensure the Wired connection is enabled.

## Test the connection

Run this in an Ubuntu terminal:

```bash
ping 192.168.0.50
```

Wait for repeated replies. A healthy direct-link test should not show timeouts or `Destination Host Unreachable`; press `Ctrl+C` and check for `0% packet loss`.

Ping only verifies IP reachability. After it is stable, start the intended UDP client and confirm telemetry is arriving.

## UDP data flow

- The STM32 opens a UDP socket on port `5000` and receives command packets from the PC.
- The STM32 sends telemetry packets to the PC at `192.168.0.28:5001`.
- In the ROS 2 workflow, `readserial` receives telemetry on UDP `5001` and sends periodic neutral command/keepalive packets to the STM32 on UDP `5000`.
- The PC controller application is an alternative UDP client. Do not run it together with ROS 2 `readserial`, because both need the PC telemetry port `5001`.

If ping succeeds but telemetry is missing, check the UDP client, port `5001`, the host firewall, and whether another process already owns that port. On Ubuntu with UFW enabled, the host may need to allow incoming UDP port `5001`:

```bash
sudo ufw status
sudo ufw allow 5001/udp
```