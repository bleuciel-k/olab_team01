from time import monotonic_ns

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from camera_qos import latest_qos
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

MAX_DELAY_NS = 350_000_000
MAX_USB_AGE_NS = 1_000_000_000
SIGN_NAMES = {'LEFT': '左', 'RIGHT': '右', 'DIAMOND': 'ゴール', 'NONE': 'なし'}


class CameraSigns(Node):
    def __init__(self, detector):
        super().__init__('camera_signs')
        self.detector = detector
        self.topic = self.declare_parameter('image_topic', '/image_raw').value
        self.show_image = self.declare_parameter('show_image', False).value
        self.usb_timing = self.declare_parameter('usb_timing', False).value
        self.usb_baseline = None
        self.usb_samples = 0
        self.bridge = CvBridge()
        self.last_frame = None
        self.last_started = None
        self.last_received = None
        self.min_offset_ns = None
        self.last_stamp_ns = None
        self.compressed = self.topic.endswith('/compressed')
        self.publisher = self.create_publisher(String, '/sign_direction', latest_qos())
        self.subscription = self.create_subscription(
            CompressedImage if self.compressed else Image, self.topic, self.on_image, latest_qos()
        )
        self.watchdog = self.create_timer(2.0, self.check_input)
        self.get_logger().info(f'{self.topic} → /sign_direction')

    def check_input(self):
        now = monotonic_ns()
        if self.last_received is None or now - self.last_received > 2_000_000_000:
            self.get_logger().warning(f'{self.topic} の画像が届いていません')
        elif self.last_frame is None or now - self.last_frame > 2_000_000_000:
            self.get_logger().warning('画像を受信していますが、有効な処理結果がありません。')

    def on_image(self, msg):
        self.last_received = monotonic_ns()
        stamp = msg.header.stamp
        captured_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        delay_ns = self.frame_delay(captured_ns)
        if delay_ns is None or delay_ns > MAX_DELAY_NS:
            return
        if self.last_started is not None and self.last_received - self.last_started < 100_000_000:
            return
        self.last_started = self.last_received
        try:
            if self.compressed:
                frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            height, width = frame.shape[:2]
            if width > 320:
                size = (320, max(1, round(height * 320 / width)))
                frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
            label, box = self.detector(frame)
        except (CvBridgeError, cv2.error, ValueError, TypeError) as error:
            self.get_logger().error(f'画像処理エラー: {error}', throttle_duration_sec=2.0)
            return

        finished = monotonic_ns()
        processing_ns = finished - self.last_received
        if delay_ns + processing_ns > MAX_DELAY_NS:
            self.get_logger().warning('画像処理時間を含む遅延が上限を超えました。', throttle_duration_sec=2.0)
            return
        if self.usb_timing and self.get_clock().now().nanoseconds - captured_ns > MAX_USB_AGE_NS:
            return
        self.last_frame = finished
        self.publisher.publish(String(data=label))
        height, width = frame.shape[:2]
        self.get_logger().info(
            f'画像受信 {width}x{height} / 判定 {SIGN_NAMES[label]} / '
            f'処理 {processing_ns / 1e6:.0f} ミリ秒 / 購読数 {self.publisher.get_subscription_count()}',
            throttle_duration_sec=1.0
        )
        if self.show_image:
            display = frame.copy()
            if box:
                x, y, w, h = box
                cv2.rectangle(display, (x, y), (x + w, y + h), (0, 255, 0), 2)
            if label in ('LEFT', 'RIGHT'):
                start, end = ((55, 24), (12, 24)) if label == 'LEFT' else ((12, 24), (55, 24))
                cv2.arrowedLine(display, start, end, (0, 255, 0), 3)
            elif label == 'DIAMOND':
                cv2.drawMarker(display, (32, 24), (0, 255, 0), cv2.MARKER_DIAMOND, 32, 3)
            cv2.imshow('標識認識', display)
            cv2.waitKey(1)

    def frame_delay(self, captured_ns):
        if not captured_ns:
            self.get_logger().warning('画像の時刻が未設定です。', throttle_duration_sec=2.0)
            return None
        age_ns = self.get_clock().now().nanoseconds - captured_ns
        if self.usb_timing:
            return self.usb_delay(captured_ns, age_ns)
        if abs(age_ns) > 60_000_000_000:
            # 時計が異なる場合は、最短の受信時間との差から追加の遅延を測る。
            offset = self.last_received - captured_ns
            if self.min_offset_ns is None:
                self.get_logger().warning(
                    'カメラと受信側の時刻差が大きいため、相対遅延で判定します。'
                )
                self.min_offset_ns = offset
                self.last_stamp_ns = captured_ns
                return None
            self.min_offset_ns = min(self.min_offset_ns, offset)
            age_ns = offset - self.min_offset_ns
        elif self.min_offset_ns is not None:
            self.min_offset_ns = None
            self.last_stamp_ns = None

        if age_ns < -MAX_DELAY_NS:
            self.get_logger().warning('画像の時刻が未来です。時計を確認してください。', throttle_duration_sec=2.0)
            return None
        if self.last_stamp_ns is not None and captured_ns <= self.last_stamp_ns:
            return None
        self.last_stamp_ns = captured_ns
        if age_ns > MAX_DELAY_NS:
            self.get_logger().warning(
                f'遅延した画像を破棄しました（{age_ns / 1e6:.0f} ミリ秒）。',
                throttle_duration_sec=2.0
            )
        return max(0, age_ns)

    def usb_delay(self, captured_ns, age_ns):
        # 同一機器上の USB カメラだけを対象とし、時刻差には絶対上限も設ける。
        if not 0 <= age_ns <= MAX_USB_AGE_NS:
            self.get_logger().warning(
                f'USB 画像の時刻差が範囲外です（{age_ns / 1e6:.0f} ミリ秒）。',
                throttle_duration_sec=2.0,
            )
            return None
        if self.last_stamp_ns is not None and captured_ns <= self.last_stamp_ns:
            return None
        self.last_stamp_ns = captured_ns
        if self.usb_baseline is None:
            self.usb_baseline = age_ns
        self.usb_baseline = min(self.usb_baseline, age_ns)
        self.usb_samples += 1
        if self.usb_samples < 3:
            return None
        if self.usb_baseline > MAX_DELAY_NS:
            self.get_logger().warning(
                f'USB 画像の最小時刻差は {self.usb_baseline / 1e6:.0f} ミリ秒です。'
                '実際の映像遅延を確認してください。', throttle_duration_sec=10.0,
            )
        return age_ns - self.usb_baseline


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
