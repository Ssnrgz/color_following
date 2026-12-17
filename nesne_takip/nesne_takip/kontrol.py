"""controller_node: approach the colour target and stop at stop_distance (LiDAR)."""

import math
from typing import Optional

from geometry_msgs.msg import Point, Twist
from nesne_takip.control import compute_command, ControllerParams, front_distance
from nesne_takip.ros_params import declare_dataclass
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


class ControllerNode(Node):
    """10 Hz loop over the latest target (camera) and front distance (LiDAR)."""

    def __init__(self):
        super().__init__('controller_node')
        self.params = declare_dataclass(self, ControllerParams)
        rate = self.declare_parameter('rate_hz', 10.0).value

        self.target_error: Optional[float] = None
        self.streak = 0
        self.vision_stamp: Optional[Time] = None
        self.distance: Optional[float] = None
        self.scan_stamp: Optional[Time] = None
        self.last_reason = ''

        self.create_subscription(Point, '/vision/target_info', self.on_target, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / rate, self.control_loop)

    def on_target(self, msg: Point) -> None:
        self.vision_stamp = self.get_clock().now()
        if msg.z > 0.5:
            self.streak += 1
            self.target_error = msg.x
        else:
            self.streak = 0
            self.target_error = None

    def on_scan(self, msg: LaserScan) -> None:
        self.scan_stamp = self.get_clock().now()
        self.distance = front_distance(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            math.radians(self.params.front_half_angle_deg))

    def age(self, stamp: Optional[Time]) -> Optional[float]:
        if stamp is None:
            return None
        return (self.get_clock().now() - stamp).nanoseconds / 1e9

    def control_loop(self) -> None:
        cmd = compute_command(
            self.target_error, self.streak >= self.params.confirm_frames,
            self.age(self.vision_stamp), self.distance, self.age(self.scan_stamp), self.params)
        if cmd.reason != self.last_reason:
            dist = 'n/a' if self.distance is None else f'{self.distance:.2f} m'
            self.get_logger().info(f'state: {cmd.reason} (front distance {dist})')
            self.last_reason = cmd.reason
        twist = Twist()
        twist.linear.x = cmd.linear
        twist.angular.z = cmd.angular
        self.cmd_pub.publish(twist)

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop_robot()  # never leave the robot moving on exit
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
