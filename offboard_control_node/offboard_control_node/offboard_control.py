#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleLandDetected
)

class OffboardControl(Node):
    """Offboard takeoff → hover → land using PX4 uORB ↔︎ ROS2 bridge topics."""

    def __init__(self) -> None:
        super().__init__('offboard_control_takeoff_hover_land')

        # QoS: match PX4 bridge expectations (best-effort + transient local on pubs)
        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers (exact topics from your list)
        self.pub_offboard_mode = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_pub)
        self.pub_traj_sp = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_pub)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_pub)

        # Subscribers (exact topics from your list)
        self.sub_local_pos = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.cb_local_pos, qos_sub)
        self.sub_status = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.cb_status, qos_sub)
        self.sub_land = self.create_subscription(
            VehicleLandDetected, '/fmu/out/vehicle_land_detected',
            self.cb_land, qos_sub)

        # State
        self.local_pos = VehicleLocalPosition()
        self.status = VehicleStatus()
        self.land_detect = VehicleLandDetected()

        self.takeoff_height = -5.0  # NED frame (down positive) → -5 m means go up 5 m
        self.hover_duration_s = 3.0
        self.hover_start_s = None
        self.land_command_time = None

        # PX4 requires streaming setpoints before entering Offboard
        self.setpoint_warmup_count = 0
        self.setpoint_warmup_needed = 20  # 2s at 10 Hz

        self.flight_state = 'WARMUP'  # WARMUP → OFFBOARD/ARM → TAKEOFF → HOVER → LANDING → DONE

        # 10 Hz control loop
        self.timer = self.create_timer(0.1, self.on_timer)
        self.get_logger().info("Offboard control node initialized with _v1 topics.")

    # --- Callbacks ------------------------------------------------------------
    def cb_local_pos(self, msg: VehicleLocalPosition):
        self.local_pos = msg

    def cb_status(self, msg: VehicleStatus):
        self.status = msg

    def cb_land(self, msg: VehicleLandDetected):
        self.land_detect = msg

    # --- Command helpers ------------------------------------------------------
    def send_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard_mode.publish(msg)

    def send_position_sp(self, x: float, y: float, z: float, yaw_rad: float = 1.570796):  # 90°
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float(yaw_rad)
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_traj_sp.publish(msg)

    def send_vehicle_cmd(self, command, **params):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = params.get('param1', 0.0)
        msg.param2 = params.get('param2', 0.0)
        msg.param3 = params.get('param3', 0.0)
        msg.param4 = params.get('param4', 0.0)
        msg.param5 = params.get('param5', 0.0)
        msg.param6 = params.get('param6', 0.0)
        msg.param7 = params.get('param7', 0.0)
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.pub_cmd.publish(msg)

    def arm(self):
        self.send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Arm command sent.')

    def disarm(self):
        self.send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        self.get_logger().info('Disarm command sent.')

    def set_offboard_mode(self):
        # PX4: VEHICLE_CMD_DO_SET_MODE: param1=1 for custom, param2=6 for Offboard
        self.send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Switching to OFFBOARD mode.')

    def land(self):
        self.send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info('Switching to LAND.')

    # --- Control loop ---------------------------------------------------------
    def on_timer(self):
        # Always send heartbeat & a position setpoint at ≥2 Hz while Offboard is active
        self.send_offboard_heartbeat()

        if self.flight_state == 'WARMUP':
            # Stream setpoints for a short period before switching to Offboard + arming
            self.send_position_sp(0.0, 0.0, self.takeoff_height)
            self.setpoint_warmup_count += 1
            if self.setpoint_warmup_count >= self.setpoint_warmup_needed:
                self.set_offboard_mode()
                self.arm()
                self.flight_state = 'TAKEOFF'
                self.get_logger().info('Offboard engaged & arming issued. Taking off...')

        elif self.flight_state == 'TAKEOFF':
            self.send_position_sp(0.0, 0.0, self.takeoff_height)

            # Check we are in Offboard and near target altitude (z is down-positive)
            at_alt = abs(self.local_pos.z - self.takeoff_height) < 0.25
            in_offboard = (self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

            if at_alt and in_offboard:
                self.hover_start_s = self.get_clock().now().nanoseconds / 1e9
                self.flight_state = 'HOVER'
                self.get_logger().info('Reached takeoff height. Hovering for 3 s.')

        elif self.flight_state == 'HOVER':
            self.send_position_sp(0.0, 0.0, self.takeoff_height)
            now_s = self.get_clock().now().nanoseconds / 1e9
            
            # Hover countdown logic
            if self.hover_start_s is not None:
                elapsed_time = now_s - self.hover_start_s
                remaining_time = self.hover_duration_s - elapsed_time
                # Only print countdown for positive remaining time
                if remaining_time > 0:
                    # Log the remaining time to the terminal
                    self.get_logger().info(f'Hovering... {remaining_time:.1f} s remaining.')
            
            if self.hover_start_s is not None and (now_s - self.hover_start_s) >= self.hover_duration_s:
                self.land()
                self.land_command_time = now_s
                self.flight_state = 'LANDING'
                self.get_logger().info('Hover done. Initiating landing.')

        elif self.flight_state == 'LANDING':
            # Use a more robust check for a definitive landed state
            if self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND and self.land_detect.landed:
                self.disarm()
                self.get_logger().info('Landed and disarmed. Shutting down node.')
                rclpy.shutdown()
            # Add a timeout in case the landed flag is not set for a long time
            elif self.land_command_time is not None and (self.get_clock().now().nanoseconds / 1e9 - self.land_command_time) > 10.0:
                self.get_logger().warn('Landing timeout. Forcing disarm and shutdown.')
                self.disarm()
                rclpy.shutdown()

        else:
            self.get_logger().warn(f'Unknown state: {self.flight_state}')

def main(args=None):
    rclpy.init(args=args)
    node = OffboardControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()