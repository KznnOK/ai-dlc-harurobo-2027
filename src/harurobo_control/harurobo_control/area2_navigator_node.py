"""ROS 2 node driving the 4-wheel omni robot into Area 2 via ros_gz_bridge."""

from __future__ import annotations

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

from harurobo_control.omni_kinematics import DEFAULT_WHEEL_DIAMETER_M, Omni4XKinematics
from harurobo_control.waypoint_controller import WaypointSequenceController


def _yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class Area2NavigatorNode(Node):
    """Subscribes to `/odom`, publishes `/cmd_vel`, `/wheel_vel_cmd`, and `/nav_status`."""

    def __init__(self) -> None:
        super().__init__("area2_navigator")

        # Default 2-waypoint route clears the Area 1/2 wood divider (X=0.038..1.638m)
        self.declare_parameter("via_x", 2.20)
        self.declare_parameter("via_y", 0.388)
        self.declare_parameter("target_x", 2.20)
        self.declare_parameter("target_y", 1.40)
        self.declare_parameter("max_speed", 0.60)
        self.declare_parameter("tolerance", 0.06)
        self.declare_parameter("wheel_diameter", DEFAULT_WHEEL_DIAMETER_M)

        via_x = float(self.get_parameter("via_x").value)
        via_y = float(self.get_parameter("via_y").value)
        target_x = float(self.get_parameter("target_x").value)
        target_y = float(self.get_parameter("target_y").value)

        self._controller = WaypointSequenceController(
            waypoints=((via_x, via_y), (target_x, target_y)),
            max_speed_mps=float(self.get_parameter("max_speed").value),
            arrival_tolerance_m=float(self.get_parameter("tolerance").value),
        )
        self._kinematics = Omni4XKinematics(
            wheel_diameter_m=float(self.get_parameter("wheel_diameter").value),
        )

        self._pose: tuple[float, float, float] | None = None
        self._arrived_logged = False

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._wheel_pub = self.create_publisher(Float64MultiArray, "/wheel_vel_cmd", 10)
        self._status_pub = self.create_publisher(String, "/nav_status", 10)
        self._odom_sub = self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self._timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f"Area2Navigator started: via=({via_x:.2f}, {via_y:.2f}) -> "
            f"target=({target_x:.2f}, {target_y:.2f}), "
            f"wheel_d={self._kinematics.wheel_diameter_m:.3f}m"
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self._pose = (float(p.x), float(p.y), yaw)

    def _on_timer(self) -> None:
        if self._pose is None:
            return

        x, y, yaw = self._pose
        cmd = self._controller.compute(x, y, yaw)
        wheels = self._kinematics.inverse(cmd.vx, cmd.vy, cmd.wz)

        twist = Twist()
        twist.linear.x = cmd.vx
        twist.linear.y = cmd.vy
        twist.angular.z = cmd.wz
        self._cmd_pub.publish(twist)

        wheel_msg = Float64MultiArray()
        wheel_msg.data = list(wheels.as_tuple())
        self._wheel_pub.publish(wheel_msg)

        status_msg = String()
        status_msg.data = "ARRIVED" if cmd.arrived else "MOVING"
        self._status_pub.publish(status_msg)

        if cmd.arrived and not self._arrived_logged:
            self._arrived_logged = True
            self.get_logger().info(f"Reached Area 2 target at x={x:.3f}, y={y:.3f}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Area2NavigatorNode()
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
