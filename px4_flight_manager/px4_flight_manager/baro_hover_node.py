"""
Take off, hover and land a PX4 multicopter with only a barometric height estimate.

PX4 refuses position and velocity setpoints without a horizontal position
estimate, so this node uses Offboard mode with attitude and thrust setpoints:
level attitude, the heading held at takeoff, and a thrust computed here from
the EKF height, which comes from the barometer when no GPS or external vision
is fused.

Without a position estimate, a small error in PX4's tilt estimate makes the
vehicle accelerate sideways while PX4 believes it is level. With drift_comp
enabled, the node estimates its horizontal velocity from rotor drag: moving
through the air at velocity v, a multicopter's rotors produce a body-frame
force that the accelerometer reads as -drag_coeff * v on the body x and y
axes, whatever the tilt. A PI loop on that velocity commands roll and pitch.
The integral term learns the constant tilt error. This damps the drift, but
nothing measures position, so the vehicle still creeps. drag_coeff is
specific to each vehicle and must be measured before enabling drift_comp.

With estimator:=raw the node does not use PX4's EKF at all. It estimates
attitude from the raw gyro (levelled and bias-calibrated on the ground) and
height from the raw barometer and accelerometer (raw_estimator.py), runs its
own attitude loop, and sends body rate setpoints, so PX4 only runs its rate
controller. This needs /fmu/out/vehicle_air_data, which PX4 1.15 does not
publish over uXRCE-DDS by default (add it to dds_topics.yaml).

Services:
    ~/takeoff (std_srvs/Trigger): arm, switch to Offboard and climb to
        takeoff_height.
    ~/land (std_srvs/Trigger): descend at land_speed and disarm on the ground.

The node stops publishing setpoints as soon as PX4 leaves Offboard mode, so a
pilot who switches modes on the transmitter takes over.
"""

import math
from enum import Enum, auto
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import SensorCombined
from px4_msgs.msg import VehicleAirData
from px4_msgs.msg import VehicleAttitudeSetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleRatesSetpoint
from px4_msgs.msg import VehicleStatus

from px4_flight_manager.raw_estimator import quat_from_euler
from px4_flight_manager.raw_estimator import RawEstimator
from px4_flight_manager.raw_estimator import quat_conj
from px4_flight_manager.raw_estimator import quat_mul

GRAVITY = 9.80665


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


class State(Enum):
    IDLE = auto()       # disarmed or not in Offboard: publishes nothing
    PRESTREAM = auto()  # streams zero-thrust setpoints before the mode switch
    ARMING = auto()     # requests Offboard and arm until PX4 reports both
    CLIMB = auto()      # height reference rises at climb_speed
    HOVER = auto()      # height reference held at takeoff_height
    LAND = auto()       # height reference falls at land_speed until on the ground
    DISARM = auto()     # landed: zero thrust and disarm requests


class BaroHoverNode(Node):
    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
    ARMING_STATE_ARMED = 2
    NAVIGATION_STATE_OFFBOARD = 14

    def __init__(self):
        super().__init__("baro_hover")

        p = self.declare_parameter
        p("vehicle_status_topic", "/fmu/out/vehicle_status")
        # "ekf": PX4's EKF height and attitude. "raw": the node's own estimator
        # from the raw gyro, accelerometer and barometer, and body rate setpoints.
        p("estimator", "ekf")
        p("ground_calib_time", 5.0)    # s at rest before arming (raw): gyro bias and level
        # deg; the roll and pitch the accelerometer reports with the vehicle
        # truly level (raw). Measure it, or trim it from the drift direction.
        p("level_roll_deg", 0.0)
        p("level_pitch_deg", 0.0)
        p("baro_omega", 1.0)           # rad/s; barometer/accelerometer crossover (raw)
        p("att_p", 6.5)                # 1/s; roll and pitch attitude gain (raw), as MC_ROLL_P
        p("att_p_yaw", 2.8)            # 1/s; yaw attitude gain (raw), as MC_YAW_P
        p("max_rate", 2.0)             # rad/s; roll and pitch rate limit (raw)
        p("baro_timeout", 0.5)         # s without a barometer sample before giving up (raw)
        p("takeoff_height", 1.0)       # m above the height when PX4 armed
        p("max_height", 2.5)           # m; above this the node lands
        p("climb_speed", 0.5)          # m/s
        p("land_speed", 0.3)           # m/s
        p("hover_thrust", 0.72)        # normalized; initial guess, measured on the Q-ball
        p("hover_thrust_range", 0.2)   # the integrator may move the guess by this much
        p("min_thrust", 0.10)          # lower limit while airborne
        p("max_thrust", 0.90)
        # Gains follow PX4's defaults MPC_Z_P, MPC_Z_VEL_P_ACC and MPC_Z_VEL_I_ACC.
        p("kp", 1.0)                   # (m/s) climb rate command per m of height error
        p("kv", 4.0)                   # (m/s^2) per m/s of climb rate error
        p("ki", 0.15)                  # hover thrust change per m of climb error integrated
        p("max_climb_rate", 1.0)       # m/s, limit on the climb rate command
        p("max_accel", 3.0)            # m/s^2, limit on the commanded acceleration
        p("integrator_min_height", 0.3)  # m; integrator frozen below this while landing
        p("prestream_duration", 1.0)   # s
        p("arm_timeout", 5.0)          # s
        p("height_timeout", 0.5)       # s without a valid height before landing
        p("land_floor", -0.5)          # m; height reference stops falling here
        p("touchdown_height", 0.3)     # m; on the ground below this height ...
        p("touchdown_speed", 0.1)      # m/s; ... with the climb rate under this ...
        p("touchdown_time", 1.0)       # s; ... for this long
        p("rate", 50.0)                # Hz
        # Drift compensation from rotor drag (off until drag_coeff is measured).
        p("drift_comp", False)
        p("drag_coeff", 0.12)          # 1/s; body accel per m/s of airspeed (x500: 0.12)
        p("drag_filter_tau", 0.5)      # s; low-pass on the body x/y accelerometer
        p("drag_calib_time", 1.0)      # s after liftoff to average the accel offset
        p("kvh", 1.0)                  # (m/s^2) per m/s of horizontal velocity
        p("kih", 0.3)                  # (m/s^2) per m of horizontal velocity integrated
        p("max_tilt_deg", 5.0)         # limit on the roll and pitch commands

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.takeoff_height = float(g("takeoff_height"))
        self.max_height = float(g("max_height"))
        self.climb_speed = float(g("climb_speed"))
        self.land_speed = float(g("land_speed"))
        self.hover_thrust = float(g("hover_thrust"))
        self.hover_thrust_range = float(g("hover_thrust_range"))
        self.min_thrust = float(g("min_thrust"))
        self.max_thrust = float(g("max_thrust"))
        self.kp = float(g("kp"))
        self.kv = float(g("kv"))
        self.ki = float(g("ki"))
        self.max_climb_rate = float(g("max_climb_rate"))
        self.max_accel = float(g("max_accel"))
        self.integrator_min_height = float(g("integrator_min_height"))
        self.prestream_duration = float(g("prestream_duration"))
        self.arm_timeout = float(g("arm_timeout"))
        self.height_timeout = float(g("height_timeout"))
        self.land_floor = float(g("land_floor"))
        self.touchdown_height = float(g("touchdown_height"))
        self.touchdown_speed = float(g("touchdown_speed"))
        self.touchdown_time = float(g("touchdown_time"))
        self.dt = 1.0 / float(g("rate"))
        self.raw = g("estimator") == "raw"
        if g("estimator") not in ("ekf", "raw"):
            raise ValueError("estimator must be 'ekf' or 'raw'")
        self.ground_calib_time = float(g("ground_calib_time"))
        self.att_p = float(g("att_p"))
        self.att_p_yaw = float(g("att_p_yaw"))
        self.max_rate = float(g("max_rate"))
        self.baro_timeout = float(g("baro_timeout"))
        self.level_roll = math.radians(float(g("level_roll_deg")))
        self.level_pitch = math.radians(float(g("level_pitch_deg")))
        self.est = RawEstimator(omega=float(g("baro_omega")))
        self.last_baro_time = -math.inf
        self.drift_comp = bool(g("drift_comp"))
        self.drag_coeff = float(g("drag_coeff"))
        self.drag_filter_tau = float(g("drag_filter_tau"))
        self.drag_calib_time = float(g("drag_calib_time"))
        self.kvh = float(g("kvh"))
        self.kih = float(g("kih"))
        self.max_tilt = math.radians(float(g("max_tilt_deg")))

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.att_sp_pub = self.create_publisher(
            VehicleAttitudeSetpoint, "/fmu/in/vehicle_attitude_setpoint", 10)
        self.rates_sp_pub = self.create_publisher(
            VehicleRatesSetpoint, "/fmu/in/vehicle_rates_setpoint", 10)
        # Raw estimator output: roll, pitch, yaw (deg) and height, climb rate.
        self.raw_att_pub = self.create_publisher(Vector3Stamped, "~/raw_attitude", 10)
        self.raw_hgt_pub = self.create_publisher(Vector3Stamped, "~/raw_height", 10)
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        # Body-frame velocity from drag (x forward, y right) and tilt commands.
        self.vel_pub = self.create_publisher(Vector3Stamped, "~/drag_velocity", 10)
        self.tilt_pub = self.create_publisher(Vector3Stamped, "~/tilt_command", 10)

        self.create_subscription(
            VehicleStatus, g("vehicle_status_topic"), self.on_status,
            qos_profile_sensor_data)
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position",
            self.on_local_position, qos_profile_sensor_data)

        if self.raw:
            self.create_subscription(
                VehicleAirData, "/fmu/out/vehicle_air_data", self.on_air_data,
                qos_profile_sensor_data)
        if self.drift_comp or self.raw:
            self.create_subscription(
                SensorCombined, "/fmu/out/sensor_combined", self.on_sensor_combined,
                qos_profile_sensor_data)

        self.create_service(Trigger, "~/takeoff", self.on_takeoff)
        self.create_service(Trigger, "~/land", self.on_land)

        self.status: Optional[VehicleStatus] = None
        self.yaw: Optional[float] = None
        self.touchdown_since: Optional[float] = None

        # Height above the arming point, z-up, from the EKF (barometer-aided).
        self.z_ned: Optional[float] = None
        self.vz_ned = 0.0
        self.z_reset_counter: Optional[int] = None
        self.last_height_time = -math.inf
        self.z0_ned = 0.0

        self.state = State.IDLE
        self.state_start = self.now()
        self.last_command_time = -math.inf
        self.h_ref = 0.0
        self.yaw_sp = 0.0
        self.integral = 0.0
        self.thrust = 0.0

        # Drift compensation state, body frame (x forward, y right).
        self.acc_f = [0.0, 0.0]           # low-passed accelerometer x, y
        self.acc_last_us: Optional[int] = None
        self.acc_offset: Optional[list] = None
        self.calib_sum = [0.0, 0.0]
        self.calib_start: Optional[float] = None
        self.vel_int = [0.0, 0.0]
        self.roll_sp = 0.0
        self.pitch_sp = 0.0

        self.create_timer(self.dt, self.step)
        self.get_logger().info("baro_hover ready. Call ~/takeoff and ~/land.")

    # ------------------------------------------------------------------
    # Subscriptions and services
    # ------------------------------------------------------------------

    def on_status(self, msg: VehicleStatus):
        self.status = msg

    def on_local_position(self, msg: VehicleLocalPosition):
        if math.isfinite(msg.heading):
            self.yaw = float(msg.heading)
        if not (msg.z_valid and msg.v_z_valid):
            return
        # The EKF shifts z when it resets its height; shift the reference too.
        if (self.z_reset_counter is not None
                and msg.z_reset_counter != self.z_reset_counter):
            self.z0_ned += msg.delta_z
        self.z_reset_counter = msg.z_reset_counter
        self.z_ned = float(msg.z)
        self.vz_ned = float(msg.vz)
        self.last_height_time = self.now()

    def on_air_data(self, msg: VehicleAirData):
        alt = float(msg.baro_alt_meter)
        if self.state == State.PRESTREAM:
            self.est.add_ground_baro(alt)
        self.est.update_baro(alt)
        self.last_baro_time = self.now()

    def on_sensor_combined(self, msg: SensorCombined):
        if self.raw:
            gyro = [float(c) for c in msg.gyro_rad]
            acc = [float(c) for c in msg.accelerometer_m_s2]
            if self.state == State.PRESTREAM:
                self.est.add_ground_imu(gyro, acc)
            else:
                self.est.update_imu(int(msg.timestamp), gyro, acc)
        if not self.drift_comp:
            return
        t = int(msg.timestamp)
        a = (float(msg.accelerometer_m_s2[0]), float(msg.accelerometer_m_s2[1]))
        if self.acc_last_us is None:
            self.acc_f = list(a)
        else:
            dt = clamp((t - self.acc_last_us) * 1e-6, 0.0, 0.1)
            alpha = dt / (self.drag_filter_tau + dt)
            for i in range(2):
                self.acc_f[i] += alpha * (a[i] - self.acc_f[i])
        self.acc_last_us = t

    def on_takeoff(self, request, response):
        if self.state != State.IDLE:
            response.success = False
            response.message = f"Busy in state {self.state.name}."
        elif not self.height_is_fresh():
            response.success = False
            response.message = "No valid height from /fmu/out/vehicle_local_position."
        elif self.raw and self.now() - self.last_baro_time > self.baro_timeout:
            response.success = False
            response.message = "No barometer from /fmu/out/vehicle_air_data."
        elif self.yaw is None or self.status is None:
            response.success = False
            response.message = "No heading or vehicle status yet."
        elif self.is_armed():
            response.success = False
            response.message = "Vehicle is already armed."
        else:
            self.z0_ned = self.z_ned
            # The raw estimator's yaw starts at 0 at takeoff.
            self.yaw_sp = 0.0 if self.raw else self.yaw
            self.est.reset_ground()
            self.est.started = False
            self.h_ref = 0.0
            self.integral = 0.0
            self.acc_offset = None
            self.calib_sum = [0.0, 0.0]
            self.calib_start = None
            self.vel_int = [0.0, 0.0]
            self.roll_sp = 0.0
            self.pitch_sp = 0.0
            self.set_state(State.PRESTREAM)
            response.success = True
            response.message = f"Taking off to {self.takeoff_height:.2f} m."
        return response

    def on_land(self, request, response):
        if self.state in (State.CLIMB, State.HOVER):
            self.start_landing("land requested")
            response.success = True
            response.message = "Landing."
        elif self.state in (State.PRESTREAM, State.ARMING):
            self.send_disarm()
            self.set_state(State.IDLE)
            response.success = True
            response.message = "Takeoff aborted."
        else:
            response.success = False
            response.message = f"Not flying (state {self.state.name})."
        return response

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def timestamp_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def set_state(self, state: State):
        if state != self.state:
            self.get_logger().info(f"{self.state.name} -> {state.name}")
            self.state = state
            self.state_start = self.now()

    def time_in_state(self) -> float:
        return self.now() - self.state_start

    def height(self) -> float:
        if self.raw:
            return self.est.h
        return -(self.z_ned - self.z0_ned)

    def climb_rate(self) -> float:
        if self.raw:
            return self.est.v
        return -self.vz_ned

    def height_is_fresh(self) -> bool:
        if self.raw:
            return self.now() - self.last_baro_time <= self.baro_timeout
        return (self.z_ned is not None
                and self.now() - self.last_height_time <= self.height_timeout)

    def is_armed(self) -> bool:
        return (self.status is not None
                and self.status.arming_state == self.ARMING_STATE_ARMED)

    def in_offboard(self) -> bool:
        return (self.status is not None
                and self.status.nav_state == self.NAVIGATION_STATE_OFFBOARD)

    def on_ground(self) -> bool:
        """
        Return True once the vehicle has stayed low and still for touchdown_time.

        PX4 1.15 does not publish vehicle_land_detected over uXRCE-DDS by
        default, so touchdown is detected here from the height estimate.
        """
        still = (self.h_ref <= self.land_floor
                 and self.height() < self.touchdown_height
                 and abs(self.climb_rate()) < self.touchdown_speed)
        if not still:
            self.touchdown_since = None
            return False
        if self.touchdown_since is None:
            self.touchdown_since = self.now()
        return self.now() - self.touchdown_since >= self.touchdown_time

    def start_landing(self, reason: str):
        self.get_logger().info(f"Landing: {reason}.")
        self.h_ref = min(self.h_ref, self.height())
        self.touchdown_since = None
        self.set_state(State.LAND)

    # ------------------------------------------------------------------
    # PX4 messages
    # ------------------------------------------------------------------

    def publish_setpoint(self, thrust: float):
        mode = OffboardControlMode()
        mode.timestamp = self.timestamp_us()
        mode.position = False
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = not self.raw
        mode.body_rate = self.raw
        self.offboard_pub.publish(mode)

        if self.raw:
            self.publish_rates(thrust)
            return

        sp = VehicleAttitudeSetpoint()
        sp.timestamp = self.timestamp_us()
        sp.q_d = quat_from_euler(self.roll_sp, self.pitch_sp, self.yaw_sp)
        sp.yaw_sp_move_rate = 0.0
        # Keep the vertical component of thrust when tilted.
        tilt_cos = math.cos(self.roll_sp) * math.cos(self.pitch_sp)
        sp.thrust_body = [0.0, 0.0, -float(thrust) / tilt_cos]
        self.att_sp_pub.publish(sp)

    def publish_rates(self, thrust: float):
        """Attitude loop on the raw estimate; send body rates and thrust to PX4."""
        sp = VehicleRatesSetpoint()
        sp.timestamp = self.timestamp_us()
        if self.est.started and thrust > 0.0:
            q_sp = quat_from_euler(self.roll_sp, self.pitch_sp, self.yaw_sp)
            q_e = quat_mul(quat_conj(self.est.q), q_sp)
            sign = 1.0 if q_e[0] >= 0.0 else -1.0
            sp.roll = clamp(2.0 * sign * self.att_p * q_e[1], -self.max_rate, self.max_rate)
            sp.pitch = clamp(2.0 * sign * self.att_p * q_e[2], -self.max_rate, self.max_rate)
            sp.yaw = clamp(2.0 * sign * self.att_p_yaw * q_e[3], -1.0, 1.0)
            thrust = thrust / max(self.est.tilt_cos(), 0.7)
        sp.thrust_body = [0.0, 0.0, -float(thrust)]
        self.rates_sp_pub.publish(sp)

        if self.est.started:
            stamp = self.get_clock().now().to_msg()
            r, pt, y = self.est.euler()
            a = Vector3Stamped()
            a.header.stamp = stamp
            a.vector.x, a.vector.y, a.vector.z = (math.degrees(r), math.degrees(pt),
                                                  math.degrees(y))
            self.raw_att_pub.publish(a)
            h = Vector3Stamped()
            h.header.stamp = stamp
            h.vector.x, h.vector.y, h.vector.z = self.est.h, self.est.v, self.est.b
            self.raw_hgt_pub.publish(h)

    def send_command(self, command: int, param1: float = 0.0,
                     param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp_us()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def send_disarm(self):
        self.send_command(self.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)

    def every(self, period: float) -> bool:
        """Return True at most once per period, for repeated PX4 commands."""
        if self.now() - self.last_command_time >= period:
            self.last_command_time = self.now()
            return True
        return False

    # ------------------------------------------------------------------
    # Height controller
    # ------------------------------------------------------------------

    def height_thrust(self, v_ref: float) -> float:
        """
        Return the thrust that tracks h_ref, with v_ref as climb rate feedforward.

        A P loop on height commands a climb rate, and a PI loop on climb rate
        commands thrust, the same structure as PX4's altitude controller. The
        P term on climb rate gives an acceleration, which the hover thrust
        scales to thrust, so kv does not depend on the vehicle's mass. The
        integral term adjusts the hover thrust itself, within
        hover_thrust_range, so a wrong hover_thrust or a sagging battery does
        not limit the thrust available to the P term.

        The integrator runs on the ground during takeoff, so that a hover
        thrust guess that is too low still lifts off. It is frozen while
        landing below integrator_min_height, so that it does not hold the
        vehicle off the ground.
        """
        h = self.height()
        v_cmd = clamp(v_ref + self.kp * (self.h_ref - h),
                      -self.max_climb_rate, self.max_climb_rate)
        e_v = v_cmd - self.climb_rate()
        if not (self.state == State.LAND and h < self.integrator_min_height):
            self.integral = clamp(self.integral + self.ki * e_v * self.dt,
                                  -self.hover_thrust_range, self.hover_thrust_range)
        hover = self.hover_thrust + self.integral
        accel = clamp(self.kv * e_v, -self.max_accel, self.max_accel)
        thrust = hover * (1.0 + accel / GRAVITY)
        return clamp(thrust, self.min_thrust, self.max_thrust)

    # ------------------------------------------------------------------
    # Drift compensation
    # ------------------------------------------------------------------

    def update_drift(self):
        """
        Set roll_sp and pitch_sp from the rotor-drag velocity estimate.

        The accelerometer's body x/y offset (sensor bias, centre of mass) is
        averaged for drag_calib_time after liftoff, when the vehicle has
        climbed straight up and has almost no horizontal velocity. Until then
        the attitude stays level. Below integrator_min_height while landing,
        the attitude is levelled for touchdown.
        """
        self.roll_sp = 0.0
        self.pitch_sp = 0.0
        if not self.drift_comp or self.acc_last_us is None:
            return
        if self.state == State.LAND and self.height() < self.integrator_min_height:
            return
        if self.acc_offset is None:
            if self.height() < 0.1:
                return
            if self.calib_start is None:
                self.calib_start = self.now()
            for i in range(2):
                self.calib_sum[i] += self.acc_f[i] * self.dt
            elapsed = self.now() - self.calib_start
            if elapsed >= self.drag_calib_time:
                self.acc_offset = [c / elapsed for c in self.calib_sum]
                self.get_logger().info(
                    "Drift compensation on. Accel offset "
                    f"x {self.acc_offset[0]:+.3f}, y {self.acc_offset[1]:+.3f} m/s^2.")
            return

        vel = [-(self.acc_f[i] - self.acc_offset[i]) / self.drag_coeff for i in range(2)]
        accel = []
        for i in range(2):
            self.vel_int[i] += vel[i] * self.dt
            a = -(self.kvh * vel[i] + self.kih * self.vel_int[i])
            a_max = GRAVITY * math.tan(self.max_tilt)
            if abs(a) > a_max:
                # Stop integrating in the direction that is already saturated.
                self.vel_int[i] -= vel[i] * self.dt
                a = clamp(a, -a_max, a_max)
            accel.append(a)
        # Forward acceleration needs nose down (negative pitch in FRD);
        # rightward acceleration needs right side down (positive roll).
        self.pitch_sp = -math.atan2(accel[0], GRAVITY)
        self.roll_sp = math.atan2(accel[1], GRAVITY)

        stamp = self.get_clock().now().to_msg()
        v = Vector3Stamped()
        v.header.stamp = stamp
        v.header.frame_id = "body_frd"
        v.vector.x, v.vector.y = vel
        self.vel_pub.publish(v)
        t = Vector3Stamped()
        t.header.stamp = stamp
        t.vector.x = math.degrees(self.roll_sp)
        t.vector.y = math.degrees(self.pitch_sp)
        self.tilt_pub.publish(t)

    # ------------------------------------------------------------------
    # State machine
    # ------------------------------------------------------------------

    def step(self):
        self.state_pub.publish(String(data=self.state.name))
        s = self.state

        if s == State.IDLE:
            return

        # A pilot who leaves Offboard takes over: stop commanding.
        if s in (State.CLIMB, State.HOVER, State.LAND) and not self.in_offboard():
            self.get_logger().warn("PX4 left Offboard mode. Pilot has control.")
            self.set_state(State.IDLE)
            return
        if s != State.PRESTREAM and s != State.ARMING and not self.is_armed():
            self.get_logger().info("Disarmed.")
            self.set_state(State.IDLE)
            return

        if s in (State.CLIMB, State.HOVER, State.LAND) and not self.height_is_fresh():
            # PX4's Land mode needs a local position estimate, so it cannot be
            # requested here. Stop streaming: after COM_OF_LOSS_T PX4 applies
            # its offboard-loss failsafe (COM_OBL_RC_ACT), which without a
            # position estimate selects Altitude, Stabilized or Descend.
            self.get_logger().error(
                "Height estimate lost. Stopped streaming; PX4 offboard-loss "
                "failsafe takes over.")
            self.set_state(State.IDLE)
            return

        if s in (State.CLIMB, State.HOVER, State.LAND):
            self.update_drift()
        else:
            self.roll_sp = 0.0
            self.pitch_sp = 0.0

        if s == State.PRESTREAM:
            self.publish_setpoint(0.0)
            if self.raw:
                # The vehicle is disarmed and at rest: collect the ground
                # samples for the gyro bias, the level and the height reference.
                if (self.time_in_state() >= max(self.prestream_duration,
                                                self.ground_calib_time)
                        and self.est.ground_ready()):
                    self.est.start(self.level_roll, self.level_pitch)
                    r, pt, _ = self.est.euler()
                    self.get_logger().info(
                        f"Raw estimator: {self.est.n} IMU samples, level roll "
                        f"{math.degrees(r):+.2f} pitch {math.degrees(pt):+.2f} deg, "
                        "gyro bias " + ", ".join(f"{b:+.4f}" for b in self.est.gyro_bias)
                        + " rad/s.")
                    self.set_state(State.ARMING)
            elif self.time_in_state() >= self.prestream_duration:
                self.set_state(State.ARMING)

        elif s == State.ARMING:
            self.publish_setpoint(0.0)
            if self.in_offboard() and self.is_armed():
                # The height estimate drifts on the ground, so take the
                # reference at arming rather than when takeoff was requested.
                self.z0_ned = self.z_ned
                self.set_state(State.CLIMB)
            elif self.time_in_state() > self.arm_timeout:
                self.get_logger().error(
                    "PX4 did not arm in Offboard. Check the PX4 console for the "
                    "failed preflight check.")
                self.send_disarm()
                self.set_state(State.IDLE)
            elif self.every(0.5):
                if not self.in_offboard():
                    self.send_command(self.VEHICLE_CMD_DO_SET_MODE, 1.0,
                                      self.PX4_CUSTOM_MAIN_MODE_OFFBOARD)
                else:
                    self.send_command(self.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

        elif s == State.CLIMB:
            self.h_ref = min(self.h_ref + self.climb_speed * self.dt,
                             self.takeoff_height)
            v_ref = self.climb_speed if self.h_ref < self.takeoff_height else 0.0
            self.thrust = self.height_thrust(v_ref)
            self.publish_setpoint(self.thrust)
            if self.h_ref >= self.takeoff_height:
                self.set_state(State.HOVER)

        elif s == State.HOVER:
            self.thrust = self.height_thrust(0.0)
            self.publish_setpoint(self.thrust)

        elif s == State.LAND:
            self.h_ref = max(self.h_ref - self.land_speed * self.dt, self.land_floor)
            v_ref = -self.land_speed if self.h_ref > self.land_floor else 0.0
            self.thrust = self.height_thrust(v_ref)
            self.publish_setpoint(self.thrust)
            if self.on_ground():
                self.set_state(State.DISARM)

        elif s == State.DISARM:
            # Without climb rate control, PX4's land detector reports landed
            # only while thrust <= MPC_MANTHR_MIN + 0.01, so command zero.
            # Touchdown needed |climb rate| < touchdown_speed for
            # touchdown_time with thrust below hover, which an airborne vehicle
            # cannot hold, and PX4 refuses the disarm until it agrees.
            self.thrust = 0.0
            self.publish_setpoint(0.0)
            if self.every(0.5):
                self.send_disarm()

        if (s in (State.CLIMB, State.HOVER) and self.height() > self.max_height):
            self.start_landing(f"height {self.height():.2f} m above max_height")


def main(args=None):
    rclpy.init(args=args)
    node = BaroHoverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
