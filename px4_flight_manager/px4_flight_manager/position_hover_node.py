"""
Take off, hold a position and land with PX4's position controller.

Needs a local position estimate in PX4: GPS outdoors, or motion capture fused
as external vision (mocap_to_px4). The node sends position setpoints in
Offboard mode and leaves the control to PX4.

Services (std_srvs/Trigger):
  ~/takeoff  arm in Offboard and climb to takeoff_height above the arming
             point, then hold that point and the heading at arming
  ~/land     switch to PX4's Land mode; PX4 descends, detects the touchdown
             and disarms

Topic ~/state (std_msgs/String): IDLE, PRESTREAM, ARMING, CLIMB, HOVER, LAND.
Leaving Offboard by any other means (the pilot changing mode) returns the node
to IDLE and stops the setpoints.
"""

import math

import rclpy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

NAN = float("nan")

CMD_DO_SET_MODE = 176
CMD_NAV_LAND = 21
CMD_ARM_DISARM = 400
MAIN_MODE_OFFBOARD = 6
ARMED = 2
NAV_OFFBOARD = 14


class PositionHover(Node):
    """Offboard position takeoff and hold, PX4 Land mode for landing."""

    def __init__(self):
        super().__init__("position_hover")
        p = self.declare_parameter
        p("vehicle_status_topic", "/fmu/out/vehicle_status")
        p("takeoff_height", 1.0)       # m above the arming point
        p("hover_tolerance", 0.1)      # m; CLIMB becomes HOVER within this of the target
        p("prestream_duration", 1.0)   # s of setpoints before PX4 accepts Offboard
        p("arm_timeout", 5.0)          # s
        p("position_timeout", 0.5)     # s without a valid local position before landing
        p("rate", 20.0)                # Hz
        g = self.get_parameter
        self.takeoff_height = g("takeoff_height").value
        self.tolerance = g("hover_tolerance").value
        self.prestream = g("prestream_duration").value
        self.arm_timeout = g("arm_timeout").value
        self.position_timeout = g("position_timeout").value

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.command_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(VehicleStatus, g("vehicle_status_topic").value,
                                 self.on_status, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position",
                                 self.on_position, qos_profile_sensor_data)
        self.create_service(Trigger, "~/takeoff", self.on_takeoff)
        self.create_service(Trigger, "~/land", self.on_land)

        self.status = None
        self.lpos = None
        self.lpos_time = -math.inf
        self.state = "IDLE"
        self.state_time = self.now()
        self.target = None             # (x, y, z, yaw) in PX4's local NED frame
        self.last_command = -math.inf
        self.create_timer(1.0 / g("rate").value, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, msg):
        self.status = msg

    def on_position(self, msg):
        self.lpos = msg
        self.lpos_time = self.now()

    def position_valid(self):
        return (self.lpos is not None and self.lpos.xy_valid and self.lpos.z_valid
                and self.now() - self.lpos_time < self.position_timeout)

    def armed(self):
        return self.status is not None and self.status.arming_state == ARMED

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f"{self.state} -> {state}")
        self.state = state
        self.state_time = self.now()

    def on_takeoff(self, request, response):
        if self.state != "IDLE":
            response.success, response.message = False, f"Busy in {self.state}."
        elif not self.position_valid():
            response.success = False
            response.message = ("No valid local position from PX4. Fuse a position source "
                                "(mocap_to_px4) first.")
        elif self.armed():
            response.success, response.message = False, "Already armed."
        else:
            lp = self.lpos
            self.target = (lp.x, lp.y, lp.z - self.takeoff_height, lp.heading)
            self.set_state("PRESTREAM")
            response.success = True
            response.message = (f"Taking off to {self.takeoff_height:.2f} m above "
                                f"({lp.x:.2f}, {lp.y:.2f}).")
        return response

    def on_land(self, request, response):
        if self.state in ("CLIMB", "HOVER", "ARMING"):
            self.send_command(CMD_NAV_LAND)
            self.set_state("LAND")
            response.success, response.message = True, "Landing."
        else:
            response.success, response.message = False, f"Not flying ({self.state})."
        return response

    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = 0  # PX4 stamps it on arrival
        msg.command = command
        msg.param1, msg.param2 = float(param1), float(param2)
        for name in ("param3", "param4", "param5", "param6", "param7"):
            setattr(msg, name, NAN)
        msg.target_system = msg.target_component = 1
        msg.source_system = msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def every(self, period):
        if self.now() - self.last_command >= period:
            self.last_command = self.now()
            return True
        return False

    def stream_setpoint(self):
        mode = OffboardControlMode()
        mode.timestamp = 0
        mode.position = True
        self.offboard_pub.publish(mode)
        sp = TrajectorySetpoint()
        sp.timestamp = 0
        x, y, z, yaw = self.target
        sp.position = [float(x), float(y), float(z)]
        sp.velocity = [NAN] * 3
        sp.acceleration = [NAN] * 3
        sp.jerk = [NAN] * 3
        sp.yaw = float(yaw)
        sp.yawspeed = NAN
        self.setpoint_pub.publish(sp)

    def step(self):
        elapsed = self.now() - self.state_time
        if self.state in ("PRESTREAM", "ARMING", "CLIMB", "HOVER"):
            if not self.position_valid():
                self.get_logger().error("Local position lost: landing.")
                self.send_command(CMD_NAV_LAND)
                self.set_state("LAND")
            else:
                self.stream_setpoint()

        if self.state == "PRESTREAM" and elapsed >= self.prestream:
            self.set_state("ARMING")
        elif self.state == "ARMING":
            offboard = self.status is not None and self.status.nav_state == NAV_OFFBOARD
            if self.armed() and offboard:
                self.set_state("CLIMB")
            elif elapsed > self.arm_timeout:
                self.get_logger().error("PX4 did not arm in Offboard; giving up.")
                self.set_state("IDLE")
            elif self.every(0.5):
                self.send_command(CMD_DO_SET_MODE, 1.0, MAIN_MODE_OFFBOARD)
                self.send_command(CMD_ARM_DISARM, 1.0)
        elif self.state in ("CLIMB", "HOVER"):
            if self.status is not None and self.status.nav_state != NAV_OFFBOARD:
                self.get_logger().warn("PX4 left Offboard: setpoints stopped.")
                self.set_state("IDLE")
            elif self.state == "CLIMB" and abs(self.lpos.z - self.target[2]) < self.tolerance:
                self.set_state("HOVER")
        elif self.state == "LAND" and not self.armed() and elapsed > 1.0:
            self.set_state("IDLE")

        self.state_pub.publish(String(data=self.state))


def main(args=None):
    rclpy.init(args=args)
    node = PositionHover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
