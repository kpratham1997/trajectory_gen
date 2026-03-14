#!/usr/bin/env python3

import math
import rclpy
import trajectory_generator

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import VehicleLocalPosition
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker


class DroneVisualizer(Node):

    def __init__(self):
        super().__init__("drone_visualizer")

        self.declare_parameter("trajectory_type", "square")
        self.trajectory_type = self.get_parameter(
            "trajectory_type"
        ).get_parameter_value().string_value

        self.get_logger().info(f"Visualizer trajectory: {self.trajectory_type}")

        qos_sub = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        qos_latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.pos_cb,
            qos_sub
        )

        self.actual_path_pub = self.create_publisher(Path, "/drone/actual_path", 10)
        self.planned_path_pub = self.create_publisher(Path, "/drone/planned_path", qos_latched)
        self.waypoint_marker_pub = self.create_publisher(Marker, "/drone/waypoints", qos_latched)
        self.orientation_marker_pub = self.create_publisher(Marker, "/drone/orientation", 10)
        self.velocity_marker_pub = self.create_publisher(Marker, "/drone/velocity_arrow", 10)

        self.actual_path = Path()
        self.actual_path.header.frame_id = "map"

        self.planned_path = Path()
        self.planned_path.header.frame_id = "map"

        self.size = 5.0
        self.alt = -4.0

        self.origin_set = False
        self.cx = 0
        self.cy = 0
        self.cz = 0
        self.yaw0 = 0

        self.get_logger().info("Drone visualizer started")

    # -------------------------
    # NED → ENU conversion
    # -------------------------
    def ned_to_enu(self, x, y, z):
        return y, x, -z

    def vel_ned_to_enu(self, vx, vy, vz):
        return vy, vx, -vz

    # ---------- trajectory selection ----------
    def generate_selected_trajectory(self):

        cx = self.cx
        cy = self.cy
        cz = self.cz + self.alt
        yaw = self.yaw0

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
            self.get_logger().warn("Unknown trajectory, using square")
            return trajectory_generator.generate_square(cx, cy, cz, yaw, self.size)

    # ---------- publish planned path ----------
    def publish_planned_path(self):

        waypoints = self.generate_selected_trajectory()

        self.planned_path.poses.clear()

        for wp in waypoints:

            x, y, z = self.ned_to_enu(wp[0], wp[1], wp[2])

            pose = PoseStamped()
            pose.header.frame_id = "map"

            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z

            self.planned_path.poses.append(pose)

        self.planned_path_pub.publish(self.planned_path)

        marker = Marker()
        marker.header.frame_id = "map"
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD

        marker.scale.x = 0.25
        marker.scale.y = 0.25
        marker.scale.z = 0.25

        marker.color.r = 1.0
        marker.color.g = 0.2
        marker.color.b = 0.2
        marker.color.a = 1.0

        for wp in waypoints:

            x, y, z = self.ned_to_enu(wp[0], wp[1], wp[2])

            p = Point()
            p.x = x
            p.y = y
            p.z = z

            marker.points.append(p)

        self.waypoint_marker_pub.publish(marker)

    # ---------- position callback ----------
    def pos_cb(self, msg):

        if not msg.xy_valid:
            return

        x, y, z = self.ned_to_enu(msg.x, msg.y, msg.z)

        if not self.origin_set:

            self.cx = msg.x
            self.cy = msg.y
            self.cz = msg.z
            self.yaw0 = msg.heading

            self.publish_planned_path()
            self.origin_set = True

        pose = PoseStamped()
        pose.header.frame_id = "map"

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z

        self.actual_path.poses.append(pose)

        if len(self.actual_path.poses) > 2000:
            self.actual_path.poses.pop(0)

        self.actual_path_pub.publish(self.actual_path)

        marker = Marker()
        marker.header.frame_id = "map"
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        marker.scale.x = 0.8
        marker.scale.y = 0.15
        marker.scale.z = 0.15

        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z

        marker.pose.orientation.z = math.sin(msg.heading / 2.0)
        marker.pose.orientation.w = math.cos(msg.heading / 2.0)

        self.orientation_marker_pub.publish(marker)

        vx, vy, vz = self.vel_ned_to_enu(msg.vx, msg.vy, msg.vz)

        marker2 = Marker()
        marker2.header.frame_id = "map"
        marker2.type = Marker.ARROW
        marker2.action = Marker.ADD

        marker2.scale.x = 0.1
        marker2.scale.y = 0.2
        marker2.scale.z = 0.2

        marker2.color.g = 1.0
        marker2.color.a = 1.0

        start = Point()
        start.x = x
        start.y = y
        start.z = z

        end = Point()
        end.x = x + vx
        end.y = y + vy
        end.z = z + vz

        marker2.points = [start, end]

        self.velocity_marker_pub.publish(marker2)


def main():

    rclpy.init()

    node = DroneVisualizer()

    rclpy.spin(node)


if __name__ == "__main__":
    main()
