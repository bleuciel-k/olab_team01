import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from camera_qos import latest_qos
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String


class CameraSigns(Node):
    def __init__(self, detector):
        super().__init__('camera_signs')
        self.detector = detector
        self.topic = self.declare_parameter('image_topic', '/image_raw').value
        self.show_image = self.declare_parameter('show_image', False).value
        self.bridge = CvBridge()
        self.last_frame = None
        self.last_stamp_ns = None
        self.compressed = self.topic.endswith('/compressed')
        self.publisher = self.create_publisher(String, '/sign_direction', latest_qos())
        self.subscription = self.create_subscription(
            CompressedImage if self.compressed else Image, self.topic, self.on_image, latest_qos()
        )
        self.watchdog = self.create_timer(2.0, self.check_input)
        self.get_logger().info(f'{self.topic} → /sign_direction')

    def check_input(self):
        now = self.get_clock().now()
        if self.last_frame is None or (now - self.last_frame).nanoseconds > 2_000_000_000:
            self.get_logger().warning(f'{self.topic} の画像が届いていません')

    def on_image(self, msg):
        stamp = msg.header.stamp
        captured_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if captured_ns == self.last_stamp_ns:
            return
        if not self.is_fresh(captured_ns):
            return
        try:
            if self.compressed:
                frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            label, box = self.detector(frame)
        except (CvBridgeError, cv2.error, ValueError, TypeError) as error:
            self.get_logger().error(f'画像処理エラー: {error}', throttle_duration_sec=2.0)
            return

        if not self.is_fresh(captured_ns):
            return
        self.last_frame = self.get_clock().now()
        self.last_stamp_ns = captured_ns
        self.publisher.publish(String(data=label))
        height, width = frame.shape[:2]
        self.get_logger().info(
            f'画像受信 {width}x{height} / 判定 {label}',
            throttle_duration_sec=1.0
        )
        if self.show_image:
            display = frame.copy()
            if box:
                x, y, w, h = box
                cv2.rectangle(display, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(display, label, (12, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (0, 255, 0), 2)
            cv2.imshow('Camera Signs', display)
            cv2.waitKey(1)

    def is_fresh(self, captured_ns):
        age_ns = self.get_clock().now().nanoseconds - captured_ns
        if captured_ns and 0 <= age_ns <= 350_000_000:
            return True
        self.get_logger().warning(
            f'Dropping frame (age={age_ns / 1e6:.0f} ms). Check camera timestamps and clock sync.',
            throttle_duration_sec=2.0
        )
        return False


def run_camera(detector):
    rclpy.init()
    node = CameraSigns(detector)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_image:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
