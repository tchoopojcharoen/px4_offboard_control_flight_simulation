# Companion computer (Raspberry Pi)

A Raspberry Pi Zero 2 W runs the Micro XRCE-DDS agent, bridging PX4 to ROS 2 `/fmu/` topics
on the network.

| Item | Value |
|---|---|
| Pi | Wi-Fi 2.4 GHz only, Ubuntu 22.04 arm64, hostname and user `ubuntu` |
| Firmware | **PX4 1.17** |
| Link | `/dev/serial0` to TELEM2, 921600 baud |
| Agent | `microxrce-agent.service`, starts at boot |

Build `px4_msgs` from `release/1.17` for the vehicle. The simulation uses 1.15.4, and a
mismatched build lists the topics but receives nothing.

## Wiring and parameters

| Pi header pin | TELEM2 pin |
|---|---|
| 8 (TX) | 3 (RX) |
| 10 (RX) | 2 (TX) |
| 6 (GND) | 6 (GND) |

PX4: `UXRCE_DDS_CFG=102` (TELEM2), `SER_TEL2_BAUD=921600`, `MAV_1_CONFIG=0` (keeps MAVLink
off TELEM2). `uxrce_dds_client status` in the MAVLink Console shows the session.

## Reach the Pi

- **USB:** use the Pi's middle port, marked USB. The Pi appears at `192.168.7.2`. Give the
  laptop a static address:

  ```bash
  nmcli con add type ethernet con-name pi-usb match.driver cdc_ether \
    ipv4.method manual ipv4.addresses 192.168.7.1/24 ipv4.never-default yes
  ssh ubuntu@192.168.7.2
  ```

- **Wi-Fi:** the Pi joins `cams_multiagent_system` (DHCP, no internet).

## Use ROS 2 from a laptop

1. Join the laptop to `cams_multiagent_system`.
2. Restart the agent ([Known problems](#known-problems)):
   `ssh -t ubuntu@<pi address> sudo systemctl restart microxrce-agent`
3. Source ROS 2 Humble and `px4_msgs` from `release/1.17`, built outside the home folder.
4. `ros2 topic list | grep /fmu/` lists about 65 topics, and
   `ros2 topic echo /fmu/out/vehicle_status_v1` prints messages.

Arm with this command (propellers off); `param1: 0.0` disarms:

```bash
ros2 topic pub -w 1 --once --qos-reliability best_effort /fmu/in/vehicle_command \
  px4_msgs/msg/VehicleCommand "{command: 400, param1: 1.0, target_system: 1, \
  target_component: 1, source_system: 1, source_component: 1, from_external: true}"
```

Leave `timestamp` at 0; PX4 stamps messages on arrival.

## Known problems

- The agent starts before Wi-Fi has an address and then advertises only USB and loopback,
  so a laptop on Wi-Fi sees no topics. Restart the agent after every boot.

## Rebuild the SD card

Start from Ubuntu 22.04 Server with ROS 2 Humble. Free the serial port (remove
`console=serial0,115200` from `cmdline.txt` and mask `serial-getty@ttyS0.service`), give
`usb0` the address 192.168.7.2/24 (with `modules-load=dwc2,g_ether` in `cmdline.txt`), and
run `MicroXRCEAgent serial --dev /dev/serial0 -b 921600` as a systemd service.
See the [PX4 Raspberry Pi guide](https://docs.px4.io/main/en/companion_computer/pixhawk_rpi).
