# PX4 Offboard Flight Simulation Stack

A modular ROS 2 (Humble) stack for PX4 SITL + Gazebo Harmonic offboard
velocity control. The drone is treated as a 3D velocity-controlled point mass
with yaw-rate input: a **flight manager** owns all PX4/FMU interfacing
(arming, mode switching, takeoff/land, frame conversion), and a
**lifecycle-managed controller** computes the actual trajectory-tracking
commands — independently activatable, deactivatable, and swappable at
runtime without ever dropping the PX4 Offboard connection.

![Gazebo (left) and RViz2 (right) showing the drone tracking a circular reference trajectory](docs/demo.gif)

## Packages

| Package | Description |
|---|---|
| [`px4_flight_manager`](px4_flight_manager/) | Owns PX4 flight-mode switching (arm, Offboard, takeoff, land) and all `/fmu/...` topic interfacing, including the Gazebo-world → PX4-NED frame conversion. Relays commands from an active controller, or falls back to a safe hover if none is active. |
| [`flight_controller`](flight_controller/) | Hosts trajectory controller nodes as ROS 2 `LifecycleNode`s. Ships with `diff_drive_controller_node` (differential-drive circular-trajectory tracking). Stands by (`unconfigured`) until explicitly activated. |
| [`gz_tf2`](gz_tf2/) | Bridges Gazebo Transport ground-truth model pose directly into ROS 2 as `PoseStamped` + TF, bypassing `ros_gz_bridge` (which loses frame IDs on this setup). |

## Architecture

```text
PX4 SITL + Gazebo Harmonic
        |
        | Gazebo Transport
        v
      gz_tf2  ──────────────────────────────► /gazebo/<model>/ground_truth_pose
                                                          |         + TF (world -> model)
        +-------------------------------------------------+
        v                                                 v
 px4_flight_manager                                flight_controller
 (state machine: arm,                        (LifecycleNode: unconfigured ->
  takeoff, hold, land)                         inactive -> active, on demand)
        |    ^
        |    | /controller/cmd_vel
        |    | (geometry_msgs/TwistStamped, world frame)
        |    +----------------------------------------------+
        v
 /fmu/in/offboard_control_mode
 /fmu/in/trajectory_setpoint
 /fmu/in/vehicle_command   (PX4 uXRCE-DDS, via MicroXRCEAgent)
```

The flight manager continuously streams Offboard setpoints to PX4 (required —
PX4 drops out of Offboard mode if the stream stops). While in its `HOLD`
state, it relays whatever velocity command the active controller most
recently published; if no controller is active (or its commands have gone
stale), it holds a safe hover instead. This means:

- A controller never talks to PX4 directly, and never needs to know PX4's
  NED frame conventions — it just publishes world-frame velocity/yaw-rate.
- Deactivating a controller mid-flight is always safe — the drone hovers.
- Multiple controller implementations can share the same flight manager.

## Prerequisites

- Ubuntu 22.04
- ROS 2 Humble — **this is the only ROS 2 distribution this stack has been
  tested with.** It may work on other distros/platforms, but that hasn't been
  verified.
- Gazebo Harmonic
- **PX4 SITL and MicroXRCEAgent already installed and working** — this repo
  assumes you can already run `make px4_sitl gz_x500` and `MicroXRCEAgent`
  successfully (installation of those is out of scope here; see the
  [PX4 docs](https://docs.px4.io/main/en/ros2/user_guide.html)).
- `px4_msgs` built in a sibling workspace (not resolvable via `rosdep` — it's
  a custom message package):
  ```bash
  mkdir -p ~/px4_ros2_ws/src
  cd ~/px4_ros2_ws/src
  git clone https://github.com/PX4/px4_msgs.git
  cd ~/px4_ros2_ws
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install
  ```
  > **Tip:** the exact path `~/px4_ros2_ws` matters — it's hardcoded in
  > `px4_flight_manager/scripts/ensure_sim_ready.sh` and referenced
  > throughout this README. If you already have `px4_msgs` built in a
  > differently-named workspace, symlink it instead of rebuilding:
  > `ln -s ~/<your-workspace> ~/px4_ros2_ws`.
- Gazebo Transport Python bindings (system apt package, used directly by
  `gz_tf2`, also not resolvable via `rosdep`):
  ```bash
  sudo apt update
  sudo apt install -y python3-gz-transport13
  ```

No `requirements.txt` / pip dependencies — every node here uses only the
Python standard library plus `rclpy` and standard ROS 2 message packages.

## Installation

```bash
mkdir -p ~/px4_flight_ws/src
cd ~/px4_flight_ws/src
git clone <this-repo-url> .          # clone this repo's contents into src/

cd ~/px4_flight_ws
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash   # px4_msgs, from Prerequisites

rosdep install --from-paths src --ignore-src -r -y

colcon build
source install/setup.bash
```

## Configuration

Both nodes read parameters from YAML files (paths are launch arguments, see
below; defaults shown):

**`~/px4_flight_manager_params.yaml`**
```yaml
px4_flight_manager_node:
  ros__parameters:
    ground_truth_topic: "/gazebo/x500_0/ground_truth_pose"
    vehicle_status_topic: "/fmu/out/vehicle_status_v4"
    land_detected_topic: "/fmu/out/vehicle_land_detected"

    takeoff_altitude: 2.0
    takeoff_speed: 0.7
    prestream_duration: 1.5
    hover_altitude_gain: 1.0

    max_horizontal_speed: 1.0
    max_vertical_speed: 1.0
    max_yaw_rate: 0.8
    yaw_rate_sign: -1.0        # see "Frame Conventions" below

    pose_timeout: 0.5          # land if ground-truth pose is stale beyond this
    cmd_timeout: 0.5           # fall back to hover if no fresh cmd_vel within this
```

**`~/diff_drive_controller_params.yaml`**
```yaml
diff_drive_controller_node:
  ros__parameters:
    ground_truth_topic: "/gazebo/x500_0/ground_truth_pose"

    v_star: 0.4
    k_parallel: 0.4
    k_perp: 0.8
    k_o: 1.0

    circle_radius: 5.0
    circle_revolutions: 2.0
    turn_direction: 1.0        # +1 = CCW, -1 = CW

    target_altitude: 2.0
    altitude_gain: 1.0
    path_publish_period: 0.1   # decimation for /actual_path, /reference_path
```

## Quick Start

One command brings up the simulator (if not already running), waits for it
to be ready, then starts everything:

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
source ~/px4_flight_ws/install/setup.bash

ros2 launch flight_controller diff_drive_flight_sim.launch.py
```

Launch arguments (all optional):

| Argument | Default | Description |
|---|---|---|
| `use_rviz` | `true` | Launch RViz2 with the bundled config |
| `auto_start_sim` | `true` | Auto-detect/start PX4 SITL, Gazebo, and MicroXRCEAgent; set `false` if you're managing the simulator yourself |
| `flight_manager_params_file` | `~/px4_flight_manager_params.yaml` | |
| `controller_params_file` | `~/diff_drive_controller_params.yaml` | |
| `rviz_config` | (bundled `config/config.rviz`) | |

`configure` only needs a live ground-truth pose feed, so it can be run as
soon as the simulator is up — the vehicle is still on the ground, well
before the flight manager has armed or taken off. This validates the
controller's params/publishers/pose feed with zero flight risk:

```bash
ros2 lifecycle set /diff_drive_controller_node configure
```

The flight manager arms and takes off on its own in the background (no
controller needed for that part). Wait for it to reach `HOLD`:

```bash
ros2 topic echo /flight_manager/ready_for_control --once   # data: true
```

`activate` is the transition that actually matters physically, so it's the
one gated on `ready_for_control` — it fails fast if the flight manager
isn't hovering yet:

```bash
ros2 lifecycle set /diff_drive_controller_node activate     # starts flying
ros2 lifecycle set /diff_drive_controller_node deactivate   # pause -> safe hover
ros2 service call /flight_manager/request_land std_srvs/srv/Trigger {}   # land now
```

It also lands automatically once `circle_revolutions` is reached.

Ctrl+C on the launch process stops only the ROS 2 nodes it manages — PX4,
Gazebo, and MicroXRCEAgent are left running, so the next launch skips
straight past the readiness check.

## Topics & Services Reference

### `px4_flight_manager_node`

| Topic/Service | Type | Direction | Notes |
|---|---|---|---|
| `/gazebo/<model>/ground_truth_pose` | `geometry_msgs/PoseStamped` | sub | from `gz_tf2` |
| `/fmu/out/vehicle_status_v4` | `px4_msgs/VehicleStatus` | sub | |
| `/fmu/out/vehicle_land_detected` | `px4_msgs/VehicleLandDetected` | sub | |
| `/controller/cmd_vel` | `geometry_msgs/TwistStamped` | sub | world-frame command from the active controller |
| `/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | pub | 50Hz heartbeat |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | pub | 50Hz, NED frame |
| `/fmu/in/vehicle_command` | `px4_msgs/VehicleCommand` | pub | arm/disarm/mode/land |
| `/flight_manager/state` | `std_msgs/String` | pub | current state machine state name |
| `/flight_manager/ready_for_control` | `std_msgs/Bool` | pub | true only while in `HOLD` |
| `/flight_manager/request_land` | `std_srvs/srv/Trigger` | service | request landing from any source |

### `diff_drive_controller_node`

| Topic/Service | Type | Direction | Notes |
|---|---|---|---|
| `/gazebo/<model>/ground_truth_pose` | `geometry_msgs/PoseStamped` | sub | always live, even while inactive (used for the `configure` safety check) |
| `/flight_manager/ready_for_control` | `std_msgs/Bool` | sub | |
| `/flight_manager/state` | `std_msgs/String` | sub | runtime safety check while active |
| `/controller/cmd_vel` | `geometry_msgs/TwistStamped` | pub (lifecycle) | only actually transmits while `active` |
| `/actual_path` | `nav_msgs/Path` | pub (lifecycle) | flown path, for RViz2 |
| `/reference_path` | `nav_msgs/Path` | pub (lifecycle) | reference trajectory, for RViz2 |
| `/flight_manager/request_land` | `std_srvs/srv/Trigger` | client | called on mission-complete |

### `gazebo_ground_truth_node` (`gz_tf2`)

| Topic | Type | Direction |
|---|---|---|
| `/world/default/dynamic_pose/info` (Gazebo Transport, not ROS 2) | `gz.msgs.Pose_V` | sub |
| `/gazebo/<target_name>/ground_truth_pose` | `geometry_msgs/PoseStamped` | pub |
| `/tf` (`<parent_frame> -> <child_frame>`) | `tf2_msgs/TFMessage` | pub |

## Frame Conventions

Gazebo's world frame in this setup is **ENU** (x=East, y=North); PX4 local
setpoints are **NED** (x=North, y=East, z=Down). This is *not* a simple
identity mapping. Measured empirically (via a velocity-calibration procedure
that commands known velocities and observes the resulting Gazebo motion):

```text
x_NED = y_world   (North)
y_NED = x_world   (East)
z_NED = -z_world  (Down)
```

Yaw rate is also sign-inverted on this build: positive commanded `yawspeed`
produces negative Gazebo yaw change, hence `yaw_rate_sign: -1.0`. Both are
implemented once, in `px4_flight_manager_node`'s frame conversion — no
controller needs to reason about this.

If you're adapting this stack to a different Gazebo world/model setup, don't
assume this mapping holds — re-verify it for your setup before trusting
tracking behavior.

## Adding a New Controller

Any node that:
1. Subscribes to the ground-truth pose topic and checks its freshness in
   `on_configure` (so configuration can be validated while the vehicle is
   still on the ground, well before arming), and subscribes to
   `/flight_manager/ready_for_control` and checks it in `on_activate` (the
   transition that actually matters physically, since that's when commands
   start reaching PX4),
2. Publishes `geometry_msgs/TwistStamped` (world frame: `linear.x/y/z` =
   velocity, `angular.z` = yaw rate) on `/controller/cmd_vel` only while
   `active`,
3. Optionally calls the `/flight_manager/request_land` service when its
   mission is complete,

...can be added to `flight_controller` as another `LifecycleNode` and used
against the same `px4_flight_manager` with no changes to the manager at all.
`diff_drive_controller_node.py` is a complete reference implementation.

## Troubleshooting

- **Nothing shows in RViz2**: check the "Global Status" panel for a red
  Fixed Frame error — it defaults to `map`, but this stack publishes `world`.
  The bundled `config/config.rviz` already sets this correctly.
- **Two Gazebo GUI windows**: shouldn't happen —
  `px4_flight_manager/scripts/ensure_sim_ready.sh` specifically guards
  against this race condition (a grace period plus a cleanup pass).
- **Controller `configure` fails immediately**: it only needs a live
  ground-truth pose feed and works before arming/takeoff — this is not a
  sign the vehicle isn't flying yet. Check that `gz_tf2` (the
  `gazebo_ground_truth_node`) is actually running and publishing on the
  ground-truth pose topic.
- **Controller `activate` fails** with `"flight manager is not
  ready_for_control"`: expected/correct if the flight manager isn't in
  `HOLD` yet. Check `/flight_manager/state` and either wait for arming/
  takeoff to finish, or watch `/flight_manager/ready_for_control` for
  `true`.
- **PX4 arming denied ("no connection to GCS")**: this is not a rare edge
  case — it's the **default behavior of the `gz_x500` airframe**.
  `ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500` sets
  `param set-default NAV_DLL_ACT 2` (datalink-loss action = Return), which
  requires a live GCS/MAVLink heartbeat to arm at all. This stack talks to
  PX4 purely over uXRCE-DDS/ROS 2 — it never runs a MAVLink client (no
  QGroundControl, no MAVROS) — so without a fix, arming is blocked
  indefinitely with `Preflight Fail: No connection to the GCS` (visible via
  `ulog_messages <path-to.ulg>` on the PX4 SITL log under
  `~/PX4-Autopilot/build/px4_sitl_default/rootfs/log/`).

  The PX4 shell's usual `param set` fix doesn't apply here: this repo's
  `ensure_sim_ready.sh` starts PX4 via `make px4_sitl gz_x500` fully
  `setsid`-detached (stdout to `/dev/null`, stdin from `/dev/null`), so
  there's no interactive `pxh>` console attached to type into. The fix has
  to go over MAVLink instead. PX4's "Normal"-mode link (distinct from the
  "onboard" link on port 14580) listens on UDP port 18570 but sends its own
  heartbeats to a **fixed remote port, 14550** — a client must bind there
  to ever see them:

  ```bash
  pip install pymavlink   # one-off, not a runtime dependency of this stack

  python3 - <<'EOF'
  from pymavlink import mavutil
  import struct, time

  m = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
  hb = None
  while hb is None:
      msg = m.recv_match(blocking=True, timeout=1)
      if msg and msg.get_type() == 'HEARTBEAT' and msg.get_srcSystem() != 0:
          hb = msg
  sysid, compid = hb.get_srcSystem(), hb.get_srcComponent()

  val = struct.unpack('f', struct.pack('i', 0))[0]  # NAV_DLL_ACT = 0 (Disabled)
  m.mav.param_set_send(sysid, compid, b'NAV_DLL_ACT', val, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
  time.sleep(1)
  m.mav.command_long_send(sysid, compid, mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE, 0, 1, 0,0,0,0,0,0)
  print("NAV_DLL_ACT set to 0 and saved.")
  EOF
  ```

  Run this once, with PX4 SITL already up. The value is persisted in the
  SITL's simulated eeprom (`rootfs/parameters.bson`), so it survives future
  restarts of the same `PX4-Autopilot/build/px4_sitl_default` — you only
  need to do this once per PX4-Autopilot build, not once per launch.
  SITL-only workaround — do not use on real hardware.

## Hover nodes and the Q-ball

`px4_flight_manager` also has four nodes for hovering without the flight manager:

| Node | Purpose |
|---|---|
| `arm_disarm` | Arm and disarm PX4 through ROS 2 services. |
| `baro_hover` | Take off, hover and land on barometer height alone. |
| `mocap_to_px4` | Send a motion capture pose to PX4 as external vision. |
| `position_hover` | Take off, hold the takeoff point and land, with a position source such as `mocap_to_px4`. |

Their usage, and the setup notes for the lab's Q-ball quadrotor and its Raspberry Pi
companion computer, are in [`docs/`](docs/index.md).

## License

Apache-2.0 — see [`LICENSE`](flight_controller/LICENSE) (same text in each
package directory).
