#!/usr/bin/env python3
"""
Minimal balancing controller for a biped robot in ROS2.

This node subscribes to an IMU topic to estimate the robot's pitch and pitch
rate and computes hip and ankle torques using a simple PD controller. The
command vector is published on the effort controller command topic in the
order defined in the joint_state_broadcaster configuration.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray


class BalanceController(Node):
    """Simple PD-based balancing controller node."""

    def __init__(self) -> None:
        super().__init__("balance_controller")

        # Declare and fetch parameters for the controller gains and target pitch.
        self.declare_parameter("kp_hip", 80.0)
        self.declare_parameter("kd_hip", 4.0)
        self.declare_parameter("kp_ank", 120.0)
        self.declare_parameter("kd_ank", 6.0)
        self.declare_parameter("target_pitch_deg", 0.0)

        self.kp_hip = float(self.get_parameter("kp_hip").value)
        self.kd_hip = float(self.get_parameter("kd_hip").value)
        self.kp_ank = float(self.get_parameter("kp_ank").value)
        self.kd_ank = float(self.get_parameter("kd_ank").value)
        self.pitch_target = math.radians(
            float(self.get_parameter("target_pitch_deg").value)
        )

        # Initialize state variables.
        self.pitch: float = 0.0
        self.pitch_rate: float = 0.0

        # Subscribe to the IMU topic. Make sure that your URDF defines a sensor
        # publishing to the "imu" topic at a sufficiently high update rate.
        self.sub_imu = self.create_subscription(Imu, "imu", self.on_imu, 50)

        # Publisher for the torque commands; this must match the name of the
        # effort forward controller from your controllers.yaml file.
        self.pub_cmd = self.create_publisher(
            Float64MultiArray, "effort_group/commands", 10
        )

        # Use a timer to periodically run the control loop at 250 Hz.
        self.timer = self.create_timer(1.0 / 250.0, self.compute_control)

    def on_imu(self, msg: Imu) -> None:
        """Handle incoming IMU messages and extract pitch and pitch rate."""
        # Extract quaternion orientation.
        q = msg.orientation

        # Convert quaternion to roll, pitch, and yaw using ZYX (yaw-pitch-roll) order.
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        _ = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        # Save the pitch angle and pitch rate (assume y-axis gyro is pitch rate).
        self.pitch = pitch
        self.pitch_rate = msg.angular_velocity.y

    def compute_control(self) -> None:
        """Compute torques for hip and ankle joints using a PD controller."""
        # Error between target and measured pitch, and its derivative.
        error = self.pitch_target - self.pitch
        d_error = -self.pitch_rate

        # PD law for hip and ankle. These gains can be tuned for stability.
        tau_hip = self.kp_hip * error + self.kd_hip * d_error
        tau_ank = self.kp_ank * error + self.kd_ank * d_error

        # Publish commands for each joint in the order defined in controllers.yaml.
        cmd = Float64MultiArray()
        cmd.data = [tau_hip, tau_hip, tau_ank, tau_ank]
        self.pub_cmd.publish(cmd)


def main() -> None:
    """Entry point for the controller."""
    rclpy.init()
    controller = BalanceController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
