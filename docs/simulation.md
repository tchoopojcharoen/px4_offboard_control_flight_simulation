# Simulation

All nodes run against PX4 1.15.4 SITL with Gazebo's x500, installed as in the
[README](https://github.com/tchoopojcharoen/px4_offboard_control_flight_simulation#installation).
Each node exposes `std_srvs/Trigger` services.

## Motion capture hover (`position_hover`)

![position_hover in Gazebo](position_hover.gif)

`mocap_to_px4` sends a motion capture pose (`geometry_msgs/PoseStamped`, z up, as from
`vrpn_mocap`) to PX4 as external vision. `position_hover` takes off in Offboard to 1 m
above the arming point, holds, and lands in PX4 Land mode. It lands by itself if the
position is lost.

```bash
ros2 run px4_flight_manager mocap_to_px4 --ros-args -p pose_topic:=/vrpn_mocap/qball/pose
ros2 run px4_flight_manager position_hover
ros2 service call /position_hover/takeoff std_srvs/srv/Trigger {}
ros2 service call /position_hover/land std_srvs/srv/Trigger {}
```

PX4 needs `EKF2_EV_CTRL=11`, `EKF2_HGT_REF=3`, `EKF2_MAG_TYPE=5` and `EKF2_GPS_CTRL=0`.

In Gazebo, with the true pose from `gz_ground_truth` standing in for motion capture, the
result on 2026-12-07 was a height of 1.006 ± 0.037 m, a horizontal error of 26 mm rms
(59 mm max), and a touchdown 60 mm from the takeoff point.

## Barometer hover (`baro_hover`)

Takes off, hovers and lands on barometer height alone, with attitude and thrust setpoints.
Horizontal position is not controlled.

```bash
ros2 run px4_flight_manager baro_hover --ros-args -p hover_thrust:=0.72 -p takeoff_height:=1.0
ros2 service call /baro_hover/takeoff std_srvs/srv/Trigger {}
ros2 service call /baro_hover/land std_srvs/srv/Trigger {}
```


## Arm and disarm (`arm_disarm`)

```bash
ros2 run px4_flight_manager arm_disarm
ros2 service call /arm_disarm/arm std_srvs/srv/Trigger {}
ros2 service call /arm_disarm/disarm std_srvs/srv/Trigger {}
```

It switches to Offboard with idle setpoints so no transmitter is needed;
`-p offboard:=false` arms in the current mode. PX4 disarms after 10 s without a takeoff.

## Circle flight

![Gazebo and RViz2 tracking a circle](demo.gif)

```bash
ros2 launch flight_controller diff_drive_flight_sim.launch.py
ros2 lifecycle set /diff_drive_controller_node configure
ros2 topic echo /flight_manager/ready_for_control --once   # wait for data: true
ros2 lifecycle set /diff_drive_controller_node activate     # deactivate to hover
ros2 service call /flight_manager/request_land std_srvs/srv/Trigger {}
```

The launch starts PX4, Gazebo and the agent, and the flight manager takes off by itself.
A new controller is a lifecycle node that publishes world-frame
`geometry_msgs/TwistStamped` on `/controller/cmd_vel` while active; copy
`diff_drive_controller_node.py`.

Gazebo's world is ENU and PX4 is NED: `x_NED = y_world`, `y_NED = x_world`,
`z_NED = -z_world`, and yaw rate is inverted.

## Problems

| Problem | Fix |
|---|---|
| RViz2 shows nothing | Fixed Frame must be `world`. |
| `activate` fails | Wait for `/flight_manager/state` to reach `HOLD`. |
| Topics listed but no data | `px4_msgs` does not match the PX4 version. |
| Arming denied, "No connection to the GCS" | Open QGroundControl, which connects to SITL by itself, and set `NAV_DLL_ACT` to 0. Never on the vehicle. |

SITL logs are in `deps/PX4-Autopilot/build/px4_sitl_default/rootfs/log/`.
