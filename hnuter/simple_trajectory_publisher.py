#!/usr/bin/env python3
"""
Simple PX4 Offboard trajectory publisher for HNUTER SITL tests.

This node publishes position setpoints to PX4 through px4_msgs:
  /fmu/in/offboard_control_mode
  /fmu/in/trajectory_setpoint
  /fmu/in/vehicle_command

The setpoints use PX4's NED frame. For example, z = -1.5 means 1.5 m above
the local origin.
"""

import math
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleStatus


@dataclass(frozen=True)
class Waypoint:
    time_s: float
    x: float
    y: float
    z: float
    yaw: float


class SimpleTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('hnuter_simple_trajectory_publisher')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        command_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', command_qos)

        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self.vehicle_status_callback, qos)

        self.nav_state = None
        self.arming_state = None
        self.offboard_counter = 0
        self.trajectory_start_us = None
        self.offboard_requested = False
        self.arm_requested = False

        self.timer_period_s = 0.05
        self.offboard_warmup_ticks = 30
        self.timer = self.create_timer(self.timer_period_s, self.timer_callback)

        # NED waypoints: take off, draw a small square, return to hover.
        self.waypoints = [
            Waypoint(0.0, 0.0, 0.0, -1.5, 0.0),
            Waypoint(4.0, 1.0, 0.0, -1.5, 0.0),
            Waypoint(8.0, 1.0, 1.0, -1.5, math.pi / 2.0),
            Waypoint(12.0, 0.0, 1.0, -1.5, math.pi),
            Waypoint(16.0, 0.0, 0.0, -1.5, -math.pi / 2.0),
            Waypoint(20.0, 0.0, 0.0, -1.5, 0.0),
        ]

        self.get_logger().info(
            'HNUTER simple trajectory publisher started. '
            'Run MicroXRCEAgent and PX4 SITL before this node.'
        )

    def vehicle_status_callback(self, msg: VehicleStatus):
        self.nav_state = int(msg.nav_state)
        self.arming_state = int(msg.arming_state)

    def timer_callback(self):
        self.publish_offboard_control_mode()
        self.publish_trajectory_setpoint()

        if self.offboard_counter < self.offboard_warmup_ticks:
            self.offboard_counter += 1
            return

        if not self.offboard_requested:
            self.set_offboard_mode()
            self.offboard_requested = True
            self.get_logger().info('Requested Offboard mode.')
            return

        if not self.arm_requested:
            self.arm()
            self.arm_requested = True
            self.get_logger().info('Requested Arm.')

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self.timestamp_now_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False

        if hasattr(msg, 'thrust_and_torque'):
            msg.thrust_and_torque = False
        if hasattr(msg, 'direct_actuator'):
            msg.direct_actuator = False

        self.offboard_control_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self):
        if self.trajectory_start_us is None:
            self.trajectory_start_us = self.timestamp_now_us()

        elapsed_s = (self.timestamp_now_us() - self.trajectory_start_us) * 1e-6
        waypoint = self.interpolate_waypoint(elapsed_s)

        msg = TrajectorySetpoint()
        msg.timestamp = self.timestamp_now_us()
        msg.position = [waypoint.x, waypoint.y, waypoint.z]
        msg.velocity = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.jerk = [float('nan'), float('nan'), float('nan')]
        msg.yaw = waypoint.yaw
        msg.yawspeed = float('nan')

        self.trajectory_setpoint_pub.publish(msg)

    def interpolate_waypoint(self, elapsed_s: float) -> Waypoint:
        if elapsed_s <= self.waypoints[0].time_s:
            return self.waypoints[0]

        if elapsed_s >= self.waypoints[-1].time_s:
            return self.waypoints[-1]

        for current_wp, next_wp in zip(self.waypoints[:-1], self.waypoints[1:]):
            if current_wp.time_s <= elapsed_s <= next_wp.time_s:
                ratio = (elapsed_s - current_wp.time_s) / (next_wp.time_s - current_wp.time_s)
                smooth_ratio = 0.5 - 0.5 * math.cos(math.pi * ratio)
                return Waypoint(
                    elapsed_s,
                    self.lerp(current_wp.x, next_wp.x, smooth_ratio),
                    self.lerp(current_wp.y, next_wp.y, smooth_ratio),
                    self.lerp(current_wp.z, next_wp.z, smooth_ratio),
                    self.lerp_angle(current_wp.yaw, next_wp.yaw, smooth_ratio),
                )

        return self.waypoints[-1]

    @staticmethod
    def lerp(start: float, end: float, ratio: float) -> float:
        return start + (end - start) * ratio

    @staticmethod
    def lerp_angle(start: float, end: float, ratio: float) -> float:
        delta = math.atan2(math.sin(end - start), math.cos(end - start))
        return math.atan2(math.sin(start + delta * ratio), math.cos(start + delta * ratio))

    def publish_vehicle_command(self, command: int, **params):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp_now_us()
        msg.command = command
        msg.param1 = float(params.get('param1', 0.0))
        msg.param2 = float(params.get('param2', 0.0))
        msg.param3 = float(params.get('param3', 0.0))
        msg.param4 = float(params.get('param4', 0.0))
        msg.param5 = float(params.get('param5', 0.0))
        msg.param6 = float(params.get('param6', 0.0))
        msg.param7 = float(params.get('param7', 0.0))
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def set_offboard_mode(self):
        command = getattr(VehicleCommand, 'VEHICLE_CMD_DO_SET_MODE', 176)
        self.publish_vehicle_command(command, param1=1.0, param2=6.0)

    def arm(self):
        command = getattr(VehicleCommand, 'VEHICLE_CMD_COMPONENT_ARM_DISARM', 400)
        self.publish_vehicle_command(command, param1=1.0)

    def timestamp_now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleTrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
