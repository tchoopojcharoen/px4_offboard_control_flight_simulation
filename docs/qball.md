# Q-ball quadrotor

Holybro Pixhawk 6C Mini on PX4 1.17, flown with an RC transmitter. It hovers in Altitude
mode on a tether. It has no position source yet, so only manual modes arm. The ROS 2
nodes in this repository have flown only in simulation.

```{warning}
Remove the propellers for every bench test that powers the ESCs. Keep a kill switch on
the transmitter for every flight.
```

## Open problems

1. **The kill switch shares channel 5 with the mode switch** and engages in the Altitude
   position. Move it to a free switch, recalibrate the radio and set
   **Kill switch channel** before the next flight.
2. Hover needs 72% thrust and output 4 reaches its 1900 µs limit, which limits control.
3. The gains were autotuned on a tether. Check them in free flight.
4. About 1 s after liftoff, roll and pitch jump about 4° and recover within 1 s. Cause unknown.
5. No position source. Fuse motion capture with `mocap_to_px4` ({doc}`simulation`); not yet
   tried on the vehicle.

## Hardware

| Part | Value |
|---|---|
| Airframe | Generic quadcopter X, `SYS_AUTOSTART=4001` |
| Battery | 3S LiPo, about 10 000 mAh |
| ESCs | PWM, 1100 to 1900 µs, 400 Hz, I/O PWM OUT 1 to 4 |
| Propellers | 10x4.7P on the barcode arm and its opposite, 10x4.7 on the IP address arm and its opposite |
| Telemetry | 915 MHz SiK pair on TELEM1, 57600 baud |
| Companion | Raspberry Pi Zero 2 W on TELEM2 ({doc}`companion`) |

| Motor | Position (Pixhawk arrow forward) | Direction | Output |
|---|---|---|---|
| 1 | front right | CCW | 1 |
| 2 | rear left | CCW | 3 |
| 3 | front left | CW | 4 |
| 4 | rear right | CW | 2 |

ESC to motor wires: blue A, black B, red C. Swap two to reverse a motor.

## Connect

Use [QGroundControl](https://docs.qgroundcontrol.com/) over USB-C (`/dev/ttyACM0`) for
setup and logs, or over the radio (`/dev/ttyUSB0`, 57600) for monitoring. Add yourself to
the `dialout` group. If it does not connect within 15 s, run
`sudo systemctl stop ModemManager` and replug. **Not Ready** in the toolbar lists the
failed arming checks.

The radio is too slow for control: 250 ms round trip and pose at 0.5 Hz. Both radios must
have `ECC=0` (the air radio shipped with `ECC=1`, which corrupts MAVLink) and the same
`NETID=25`, `AIR_SPEED=64` and `SERIAL_SPEED=57`. Change the ground radio with `+++` and
AT commands on `/dev/ttyUSB0`.

## Before flying

All in QGroundControl, **Vehicle Configuration**, propellers off:

1. **Actuators**: run each motor and check its position and direction against the table.
2. **Sensors**: calibrate compass, gyroscope, accelerometer and level horizon after the
   Pixhawk moves. Orientation is `ROTATION_NONE`.
3. **Radio**: calibrate after any transmitter change. Arm switch is channel 6.
4. **Power**, ESC **Calibrate**, after replacing an ESC: start with the battery
   unplugged and plug it in when asked. Last done 2026-11-23.

## Take off

1. Tether it with more than 1 m of slack.
2. Select Altitude mode and arm.
3. Raise the throttle to about three quarters; it lifts off after about 3 s. Centre the
   stick to hold height.
4. Land by holding the stick slightly below centre, then disarm.

On 2026-11-26 this gave 1.2° roll and pitch deviation in a 34 s hover. Take off in
Altitude, not Stabilized: in Stabilized the rate integrator winds up on the ground and the
vehicle tips on liftoff.

## Tuning

Gains from autotune, 2026-11-26:

| Gain | Roll | Pitch | Yaw |
|---|---|---|---|
| `MC_*RATE_P` | 0.220 | 0.256 | 0.143 |
| `MC_*RATE_I` | 0.248 | 0.274 | 0.171 |
| `MC_*RATE_D` | 0.0014 | 0.0032 | 0.0006 |
| `MC_*_P` | 4.35 | 3.73 | 6.5 |

Do not autotune on a tether: autotune needs room to move before the tether goes taut, and a
taut tether becomes part of the identified model. PX4 wants free flight 4 to 20 m up. To
tune by hand, follow the
[PX4 tuning guide](https://docs.px4.io/v1.15/en/config_mc/pid_tuning_guide_multicopter_basic.html)
and read the response from the SD card log; the radio is too slow for live plots.
