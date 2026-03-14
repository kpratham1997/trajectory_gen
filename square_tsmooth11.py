#!/usr/bin/env python3

import math
import rclpy
import trajectory_generator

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


class OffboardMission(Node):

    def __init__(self):

        super().__init__("offboard_mission")

        self.get_logger().info("Mission controller started")

        self.declare_parameter("trajectory_type", "square")
        self.trajectory_type = self.get_parameter("trajectory_type").value

        self.get_logger().info(f"Trajectory selected: {self.trajectory_type}")

        qos_pub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)

        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)

        self.pub_mode = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            qos_pub)

        self.pub_sp = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            qos_pub)

        self.pub_cmd = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos_pub)

        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.pos_cb,
            qos_sub)

        self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v1",
            self.status_cb,
            qos_sub)

        self.create_subscription(
            VehicleLandDetected,
            "/fmu/out/vehicle_land_detected",
            self.land_cb,
            qos_sub)

        self.pos = VehicleLocalPosition()
        self.status = VehicleStatus()
        self.land = VehicleLandDetected()

        self.state = "WAIT"

        self.warmup_counter = 0
        self.heading_wait_counter = 0
        self.arm_sent = False

        self.alt = -4.0
        self.size = 5.0
        self.speed = 1.0

        self.original_yaw = 0.0
        self.target_yaw = 0.0

        self.waypoints = []
        self.wp_index = 0

        self.x0 = self.y0 = self.z0 = 0.0

        self.start_point = None
        self.target_point = None
        self.segment_start = 0.0

        self.last_sp = None

        self.prev_vx = 0.0
        self.prev_vy = 0.0
        self.prev_vz = 0.0

        self.timer = self.create_timer(0.05, self.loop)

    def pos_cb(self, msg):

        self.pos = msg

        if msg.xy_valid:
            self.heading_wait_counter += 1

    def status_cb(self, msg):
        self.status = msg

    def land_cb(self, msg):
        self.land = msg

    def ts(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def heartbeat(self):

        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = True
        msg.acceleration = False
        msg.timestamp = self.ts()

        self.pub_mode.publish(msg)

    def command(self, cmd, p1=0.0, p2=0.0):

        msg = VehicleCommand()

        msg.command = int(cmd)
        msg.param1 = float(p1)
        msg.param2 = float(p2)

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1

        msg.from_external = True
        msg.timestamp = self.ts()

        self.pub_cmd.publish(msg)

    def setpoint(self, x, y, z, vx, vy, vz):

        msg = TrajectorySetpoint()

        msg.position = [float(x), float(y), float(z)]
        msg.velocity = [float(vx), float(vy), float(vz)]

        msg.yaw = float(self.target_yaw)
        msg.yawspeed = float("nan")

        msg.timestamp = self.ts()

        self.pub_sp.publish(msg)

        self.last_sp = (x, y, z)

    def generate_selected_trajectory(self):

        cx = self.x0
        cy = self.y0
        cz = self.z0 + self.alt
        yaw = self.original_yaw

        t = self.trajectory_type

        if t == "square":
            return trajectory_generator.generate_square(cx, cy, cz, yaw, self.size)

        elif t == "circle":
            return trajectory_generator.generate_circle(cx, cy, cz, yaw, self.size)

        elif t == "spiral":
            return trajectory_generator.generate_spiral(cx, cy, cz, yaw, self.size)

        elif t == "figure8":
            return trajectory_generator.generate_figure8(cx, cy, cz, yaw, self.size)

        elif t == "helix":
            return trajectory_generator.generate_helix(cx, cy, cz, yaw, self.size)

        elif t == "lawnmower":
            return trajectory_generator.generate_lawnmower(cx, cy, cz, yaw)

        else:
            return trajectory_generator.generate_square(cx, cy, cz, yaw, self.size)

    def start_segment(self, start, target):

        self.start_point = start
        self.target_point = target
        self.segment_start = self.get_clock().now().nanoseconds / 1e9

    def follow_segment(self):

        now = self.get_clock().now().nanoseconds / 1e9
        t = now - self.segment_start

        dx = self.target_point[0] - self.start_point[0]
        dy = self.target_point[1] - self.start_point[1]
        dz = self.target_point[2] - self.start_point[2]

        dist = math.sqrt(dx*dx + dy*dy + dz*dz)

        if dist < 0.05:
            return True

        duration = max(dist / self.speed, 1.2)

        r = min(1.0, t / duration)

        s = 3*r*r - 2*r*r*r
        sd = (6*r - 6*r*r) / duration

        x = self.start_point[0] + s*dx
        y = self.start_point[1] + s*dy
        z = self.start_point[2] + s*dz

        vx = sd * dx
        vy = sd * dy
        vz = sd * dz

        # velocity limits
        max_xy = 1.0
        max_z = 0.6

        speed_xy = math.sqrt(vx*vx + vy*vy)

        if speed_xy > max_xy:
            scale = max_xy / speed_xy
            vx *= scale
            vy *= scale

        vz = max(-max_z, min(max_z, vz))

        # velocity smoothing
        alpha = 0.25

        self.prev_vx = (1-alpha)*self.prev_vx + alpha*vx
        self.prev_vy = (1-alpha)*self.prev_vy + alpha*vy
        self.prev_vz = (1-alpha)*self.prev_vz + alpha*vz

        vx = self.prev_vx
        vy = self.prev_vy
        vz = self.prev_vz

        # yaw follows velocity
        if speed_xy > 0.2:

            desired_yaw = math.atan2(vy, vx)

            yaw_error = math.atan2(
                math.sin(desired_yaw - self.target_yaw),
                math.cos(desired_yaw - self.target_yaw)
            )

            self.target_yaw += 0.15 * yaw_error

        self.setpoint(x, y, z, vx, vy, vz)

        dist_to_target = math.sqrt(
            (self.pos.x - self.target_point[0])**2 +
            (self.pos.y - self.target_point[1])**2 +
            (self.pos.z - self.target_point[2])**2
        )

        if self.wp_index >= 30:

            self.get_logger().info(
f"""
WP: {self.wp_index}
POS: {self.pos.x:.3f} {self.pos.y:.3f} {self.pos.z:.3f}
SP : {x:.3f} {y:.3f} {z:.3f}
TARGET: {self.target_point[0]:.3f} {self.target_point[1]:.3f} {self.target_point[2]:.3f}
VEL: {vx:.3f} {vy:.3f} {vz:.3f}
DIST: {dist_to_target:.3f}
r: {r:.3f}
"""
            )

        if r >= 0.95:
            return True

        if dist_to_target < 0.3:
            return True

        return False

    def loop(self):

        self.heartbeat()

        if not self.pos.xy_valid or not self.pos.z_valid:
            return

        if self.state == "WAIT":

            if self.land.landed and self.heading_wait_counter > 40:

                self.x0, self.y0, self.z0 = self.pos.x, self.pos.y, self.pos.z

                self.original_yaw = self.pos.heading
                self.target_yaw = self.original_yaw

                self.get_logger().info("Heading locked")

                self.waypoints = self.generate_selected_trajectory()

                self.target_point = self.waypoints[0]

                self.state = "WARMUP"

        elif self.state == "WARMUP":

            self.warmup_counter += 1

            self.setpoint(self.x0, self.y0, self.z0, 0, 0, 0)

            if self.warmup_counter >= 20 and self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:

                self.get_logger().info("Requesting OFFBOARD")
                self.command(176, 1.0, 6.0)

            if self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and not self.arm_sent:

                self.get_logger().info("Arming")
                self.command(400, 1.0)
                self.arm_sent = True

            if self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED:

                self.get_logger().info("Takeoff")

                self.start_segment(
                    (self.pos.x, self.pos.y, self.pos.z),
                    self.target_point
                )

                self.state = "TAKEOFF"

        elif self.state == "TAKEOFF":

            if self.follow_segment():
                self.state = "MOVE"

        elif self.state == "MOVE":

            if self.follow_segment():

                self.wp_index += 1

                if self.wp_index >= len(self.waypoints):

                    self.get_logger().info("Landing")
                    self.command(21)
                    self.state = "LAND"

                else:

                    new_target = self.waypoints[self.wp_index]

                    start = self.last_sp if self.last_sp else (
                        self.pos.x, self.pos.y, self.pos.z)

                    self.start_segment(start, new_target)

                    self.get_logger().info(
                        f"Waypoint {self.wp_index}/{len(self.waypoints)-1}"
                    )

        elif self.state == "LAND":

            if self.land.landed:

                self.command(400, 0.0)

                self.get_logger().info("Mission complete")

                rclpy.shutdown()


def main():

    rclpy.init()

    node = OffboardMission()

    rclpy.spin(node)


if __name__ == "__main__":
    main()
