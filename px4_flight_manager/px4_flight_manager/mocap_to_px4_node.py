"""
Send motion capture poses to PX4 as external vision odometry.

Subscribes to a geometry_msgs/PoseStamped in a world frame with z up and a body
frame with x forward, y left, z up (Vicon through vrpn_mocap, or Gazebo's
ground truth through gz_ground_truth). Publishes px4_msgs/VehicleOdometry on
/fmu/in/vehicle_visual_odometry at up to `rate` Hz.

PX4 wants a world frame with z down and a body frame with x forward, y right,
z down. Both conversions are a rotation by 180 degrees about x:
    position (x, y, z)       -> (x, -y, -z)
    quaternion (w, x, y, z)  -> (w, x, -y, -z)
The motion capture's x axis is not north, so the message uses POSE_FRAME_FRD.

timestamp and timestamp_sample are sent as 0, so PX4 stamps each message on
arrival. The transport delay goes in EKF2_EV_DELAY.

PX4 parameters for fusing it: EKF2_EV_CTRL=11 (position and yaw),
EKF2_HGT_REF=3 (vision height), EKF2_MAG_TYPE=5 (no magnetometer),
EKF2_GPS_CTRL=0.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

NAN = float("nan")


class MocapToPx4(Node):
    """Republish a PoseStamped as PX4 external vision odometry."""

    def __init__(self):
        super().__init__("mocap_to_px4")
        self.declare_parameter("pose_topic", "/vrpn_mocap/qball/pose")
        self.declare_parameter("rate", 50.0)               # Hz, upper limit
        self.declare_parameter("position_std", 0.01)       # m
        self.declare_parameter("orientation_std", 0.03)    # rad
        topic = self.get_parameter("pose_topic").value
        self.min_dt = 1.0 / self.get_parameter("rate").value
        self.pos_var = self.get_parameter("position_std").value ** 2
        self.ori_var = self.get_parameter("orientation_std").value ** 2

        self.pub = self.create_publisher(VehicleOdometry, "/fmu/in/vehicle_visual_odometry", 10)
        self.create_subscription(PoseStamped, topic, self.on_pose, qos_profile_sensor_data)
        self.last_sent = 0.0
        self.received = 0
        self.sent = 0
        self.last = None
        self.create_timer(5.0, self.report)
        self.get_logger().info(f"{topic} -> /fmu/in/vehicle_visual_odometry")

    def on_pose(self, msg):
        self.received += 1
        now = time.monotonic()
        if now - self.last_sent < self.min_dt:
            return
        p, q = msg.pose.position, msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.w, q.x, q.y, q.z)):
            return

        odom = VehicleOdometry()
        odom.timestamp = 0
        odom.timestamp_sample = 0
        odom.pose_frame = VehicleOdometry.POSE_FRAME_FRD
        odom.position = [p.x, -p.y, -p.z]
        odom.q = [q.w, q.x, -q.y, -q.z]
        odom.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        odom.velocity = [NAN] * 3
        odom.angular_velocity = [NAN] * 3
        odom.position_variance = [self.pos_var] * 3
        odom.orientation_variance = [self.ori_var] * 3
        odom.velocity_variance = [NAN] * 3
        odom.reset_counter = 0
        odom.quality = 100
        self.pub.publish(odom)
        self.last_sent = now
        self.sent += 1
        self.last = odom

    def report(self):
        if self.received == 0:
            self.get_logger().warn("No pose in the last 5 s: check the topic and the tracker.")
        else:
            x, y, z = self.last.position
            self.get_logger().info(
                f"Last 5 s: {self.received} poses in, {self.sent} sent. "
                f"PX4 frame (forward, right, down): {x:+.2f} {y:+.2f} {z:+.2f} m")
        self.received = self.sent = 0


def main(args=None):
    rclpy.init(args=args)
    node = MocapToPx4()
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
