#!/usr/bin/env python3
"""
Arm and disarm PX4 from ROS 2.

Services (std_srvs/Trigger):
  ~/arm      send MAV_CMD_COMPONENT_ARM_DISARM (arm) and wait for PX4 to report armed
  ~/disarm   send the disarm command and wait for PX4 to report disarmed

PX4 only arms in a flight mode whose inputs are present. With no RC
transmitter that is Offboard, which needs setpoints streaming. So ~/arm starts
streaming zero body rates and zero thrust (motors at idle), switches PX4 to
Offboard and arms. Streaming continues while armed and stops after disarm.
With offboard:=false the node sends only the arm command and PX4 arms in its
current mode (for example Stabilized with an RC transmitter connected).

Each call waits up to `timeout` seconds for /fmu/out/vehicle_status to show
the new arming state and returns success only when it does. On refusal the
message gives PX4's command result (for example a failed preflight check).

Topic ~/armed (std_msgs/Bool) reports PX4's arming state.

PX4 disarms by itself after COM_DISARM_PRFLT seconds (default 10) if the
vehicle has not taken off. Arming spins the motors at idle: remove the
propellers for a bench demo.
"""

import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleCommandAck
from px4_msgs.msg import VehicleRatesSetpoint
from px4_msgs.msg import VehicleStatus
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

# VehicleCommandAck.result values
ACK_RESULTS = {
    0: "accepted", 1: "temporarily rejected", 2: "denied", 3: "unsupported",
    4: "failed", 5: "in progress", 6: "cancelled",
}


class ArmDisarm(Node):

    def __init__(self):
        super().__init__("arm_disarm")
        self.declare_parameter("vehicle_status_topic", "/fmu/out/vehicle_status")
        self.declare_parameter("timeout", 3.0)
        self.declare_parameter("offboard", True)
        self.declare_parameter("prestream_time", 1.0)  # s of setpoints before Offboard
        self.timeout = float(self.get_parameter("timeout").value)
        self.offboard = bool(self.get_parameter("offboard").value)
        self.prestream_time = float(self.get_parameter("prestream_time").value)
        self.streaming = False

        self.armed = None
        self.ack = None
        self.changed = threading.Condition()

        sub_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(
            VehicleStatus, self.get_parameter("vehicle_status_topic").value,
            self.on_status, qos_profile_sensor_data, callback_group=sub_group)
        self.create_subscription(
            VehicleCommandAck, "/fmu/out/vehicle_command_ack", self.on_ack,
            qos_profile_sensor_data, callback_group=sub_group)
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.armed_pub = self.create_publisher(Bool, "~/armed", 10)
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.rates_pub = self.create_publisher(
            VehicleRatesSetpoint, "/fmu/in/vehicle_rates_setpoint", 10)
        self.create_timer(0.05, self.stream, callback_group=sub_group)

        srv_group = ReentrantCallbackGroup()
        self.create_service(Trigger, "~/arm", lambda req, res: self.request(True, res),
                            callback_group=srv_group)
        self.create_service(Trigger, "~/disarm", lambda req, res: self.request(False, res),
                            callback_group=srv_group)
        self.get_logger().info("Ready: call ~/arm or ~/disarm (std_srvs/Trigger).")

    def on_status(self, msg: VehicleStatus):
        armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        with self.changed:
            if armed != self.armed:
                if self.armed is not None:
                    self.get_logger().info("PX4 armed." if armed else "PX4 disarmed.")
                if self.armed and not armed:
                    # Disarmed by request, by PX4's preflight timeout or by the pilot.
                    self.streaming = False
                self.armed = armed
                self.changed.notify_all()
        self.armed_pub.publish(Bool(data=armed))

    def on_ack(self, msg: VehicleCommandAck):
        if msg.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            with self.changed:
                self.ack = int(msg.result)
                self.changed.notify_all()

    def now_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def stream(self):
        """Zero body rates and zero thrust in Offboard, so PX4 accepts the mode."""
        if not self.streaming:
            return
        mode = OffboardControlMode()
        mode.timestamp = self.now_us()
        mode.body_rate = True
        self.offboard_pub.publish(mode)
        sp = VehicleRatesSetpoint()
        sp.timestamp = self.now_us()
        sp.thrust_body = [0.0, 0.0, 0.0]
        self.rates_pub.publish(sp)

    def send(self, command: int, param1: float = 0.0, param2: float = 0.0):
        cmd = VehicleCommand()
        cmd.timestamp = self.now_us()
        cmd.command = command
        cmd.param1 = param1
        cmd.param2 = param2
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.command_pub.publish(cmd)

    def request(self, arm: bool, response):
        word = "arm" if arm else "disarm"
        with self.changed:
            if self.armed is None:
                response.success = False
                response.message = "No vehicle status from PX4 yet."
                return response
            if self.armed == arm:
                response.success = True
                response.message = f"Already {word}ed."
                return response
            self.ack = None

        if arm and self.offboard:
            self.streaming = True
            time.sleep(self.prestream_time)
            # MAV_CMD_DO_SET_MODE, custom main mode 6 = Offboard
            self.send(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            time.sleep(0.2)
        self.send(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0 if arm else 0.0)
        self.get_logger().info(f"Sent {word} command.")

        with self.changed:
            done = self.changed.wait_for(
                lambda: self.armed == arm or (self.ack not in (None, 0, 5)),
                timeout=self.timeout)
            if self.armed == arm:
                response.success = True
                response.message = f"PX4 {word}ed."
            elif done:
                response.success = False
                response.message = (f"PX4 refused to {word}: "
                                    f"{ACK_RESULTS.get(self.ack, self.ack)}. "
                                    "See the PX4 console for the reason.")
            else:
                response.success = False
                response.message = f"PX4 did not {word} within {self.timeout:.1f} s."
            if arm and not response.success:
                self.streaming = False
        if not response.success:
            # Success is already logged by on_status.
            self.get_logger().warn(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ArmDisarm()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
