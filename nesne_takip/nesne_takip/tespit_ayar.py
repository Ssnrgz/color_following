"""vision_node: publishes the colour target's horizontal error on /vision/target_info."""

from dataclasses import replace

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point
from nesne_takip.ros_params import declare_dataclass
from nesne_takip.vision import ColorParams, find_target, mask_of, validate
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

HSV_FIELDS = (('h_min', 179), ('s_min', 255), ('v_min', 255),
              ('h_max', 179), ('s_max', 255), ('v_max', 255))


class VisionNode(Node):
    """
    Camera image -> /vision/target_info (geometry_msgs/Point).

    x: normalised horizontal error in [-1, 1] (positive = target right of centre),
    y: blob area (px^2, downscaled image), z: 1.0 if a target is visible else 0.0.
    """

    def __init__(self):
        super().__init__('vision_node')
        self.params = declare_dataclass(self, ColorParams)
        validate(self.params)
        self.tuning_gui = self.declare_parameter('tuning_gui', False).value
        self.bridge = CvBridge()
        self.target_pub = self.create_publisher(Point, '/vision/target_info', 10)
        self.debug_pub = self.create_publisher(Image, '~/debug_image', 1)
        self.create_subscription(
            Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        if self.tuning_gui:
            self.open_trackbars()
        self.get_logger().info('vision_node ready')

    def open_trackbars(self) -> None:
        """Desktop-only HSV tuning window, seeded from the current parameters."""
        cv2.namedWindow('HSV')
        for name, maximum in HSV_FIELDS:
            cv2.createTrackbar(name, 'HSV', getattr(self.params, name), maximum, lambda _: None)

    def read_trackbars(self) -> None:
        values = {name: cv2.getTrackbarPos(name, 'HSV') for name, _ in HSV_FIELDS}
        candidate = replace(self.params, **values)
        try:
            validate(candidate)
        except ValueError:
            return  # e.g. min dragged above max: keep the last valid range
        if candidate != self.params:
            self.params = candidate
            self.get_logger().info(
                'HSV ' + ' '.join(f'{k}={v}' for k, v in values.items()),
                throttle_duration_sec=1.0)

    def on_image(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as err:
            self.get_logger().warn(f'cannot convert image: {err}', throttle_duration_sec=5.0)
            return
        if self.tuning_gui:
            self.read_trackbars()

        target = find_target(bgr, self.params)
        out = Point()
        if target:
            out.x, out.y, out.z = target.error_x, target.area, 1.0
        self.target_pub.publish(out)

        if self.tuning_gui or self.debug_pub.get_subscription_count() > 0:
            debug = bgr.copy()
            if target:
                x, y, w, h = target.box
                cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 255, 0), 2)
            if self.debug_pub.get_subscription_count() > 0:
                img = self.bridge.cv2_to_imgmsg(debug, 'bgr8')
                img.header = msg.header
                self.debug_pub.publish(img)
            if self.tuning_gui:
                cv2.imshow('mask', mask_of(bgr, self.params))
                cv2.imshow('camera', cv2.resize(debug, None, fx=0.5, fy=0.5))
                cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
