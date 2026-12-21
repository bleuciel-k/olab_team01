"""ROS 2 カメラ画像から迷路の標識を判別し、ラズパイ内部で進行方向を決定する。"""

from __future__ import annotations

from collections import deque
from statistics import median
from typing import Deque, Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

try:
    from cv_bridge import CvBridge, CvBridgeError
except ImportError:  # pragma: no cover - camera / compressed モードでは不要
    CvBridge = None
    CvBridgeError = Exception


def has_arrow_head(profile) -> bool:
    """左側の先端、幅広い矢じり、右側の一定幅の軸を確認する。"""
    width = len(profile)
    if width < 12:
        return False

    tip_slice = profile[int(width * 0.04):int(width * 0.12)]
    head_slice = profile[int(width * 0.15):int(width * 0.48)]
    shaft = profile[int(width * 0.60):int(width * 0.93)]
    if not tip_slice or not head_slice or not shaft:
        return False

    tip = median(tip_slice)
    head = max(head_slice)
    tail = median(shaft)
    return (
        head > 0
        and tip <= head * 0.62
        and head >= max(profile) * 0.88
        and head * 0.18 <= tail <= head * 0.78
        and max(shaft) - min(shaft) <= head * 0.32
    )


def is_diamond(contour, x: int, y: int, w: int, h: int, area: float) -> bool:
    """ひし形（ゴール標識）の輪郭を判定する。"""
    aspect = w / h
    if not (0.50 <= aspect <= 1.80):
        return False

    # 理想的なひし形は外接矩形面積の約50%。正方形/長方形(約1.0)を除外する。
    rect_fill = area / (w * h)
    if not (0.30 <= rect_fill <= 0.70):
        return False

    # 凸包との面積比で矢印などの凹形状を除外する。
    hull_area = cv2.contourArea(cv2.convexHull(contour))
    if hull_area <= 0 or (area / hull_area) < 0.85:
        return False

    perimeter = cv2.arcLength(contour, True)
    denom_w = max(1, w - 1)
    denom_h = max(1, h - 1)

    for eps_ratio in (0.02, 0.035, 0.05):
        poly = cv2.approxPolyDP(contour, eps_ratio * perimeter, True)
        if len(poly) == 4 and cv2.isContourConvex(poly):
            pts = [
                ((px - x) / denom_w, (py - y) / denom_h)
                for px, py in poly.reshape(-1, 2)
            ]
            left_pts = [p for p in pts if p[0] < 0.20]
            right_pts = [p for p in pts if p[0] > 0.80]
            top_pts = [p for p in pts if p[1] < 0.20]
            bottom_pts = [p for p in pts if p[1] > 0.80]
            if (
                len(left_pts) == len(right_pts) == len(top_pts) == len(bottom_pts) == 1
                and 0.20 <= left_pts[0][1] <= 0.80
                and 0.20 <= right_pts[0][1] <= 0.80
                and 0.20 <= top_pts[0][0] <= 0.80
                and 0.20 <= bottom_pts[0][0] <= 0.80
            ):
                return True

    return False


def detect_sign(
    frame, process_width: int = 320
) -> Tuple[str, Optional[Tuple[int, int, int, int]], np.ndarray]:
    """白地に黒い矢印またはひし形を探す。"""
    if process_width > 0 and frame.shape[1] > process_width:
        scale = process_width / frame.shape[1]
        new_height = max(1, int(round(frame.shape[0] * scale)))
        work_frame = cv2.resize(
            frame, (process_width, new_height), interpolation=cv2.INTER_AREA
        )
    else:
        work_frame = frame

    gray = cv2.cvtColor(work_frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    _, mask = cv2.threshold(
        gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU
    )
    # 手描きの塗りに残った細かい隙間をつないでから輪郭を取る。
    size = max(3, min(15, (min(gray.shape) // 65) | 1))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    height, width = gray.shape

    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(contour)
        if not 0.001 * height * width <= area <= 0.85 * height * width:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        border_touches = (
            int(x == 0)
            + int(y == 0)
            + int(x + w == width)
            + int(y + h == height)
        )
        if (
            min(w, h) < 12
            or w >= int(width * 0.96)
            or h >= int(height * 0.96)
            or border_touches >= 2
        ):
            continue

        box = (x, y, w, h)

        if w >= 1.15 * h:
            silhouette = mask[y:y + h, x:x + w].copy()
            silhouette.fill(0)
            cv2.drawContours(
                silhouette, [contour], -1, 255, cv2.FILLED, offset=(-x, -y)
            )
            profile = (silhouette != 0).sum(axis=0).tolist()
            left_arrow = has_arrow_head(profile)
            right_arrow = has_arrow_head(profile[::-1])
            if left_arrow != right_arrow:
                return ('LEFT' if left_arrow else 'RIGHT'), box, work_frame

        if is_diamond(contour, x, y, w, h, area):
            return 'DIAMOND', box, work_frame

    return 'NONE', None, work_frame


class DirectionDecider:
    """連続フレームで標識を確定し、一時的な見失いでも直近の方向を保持する。"""

    def __init__(
        self,
        confirm_window: int = 3,
        confirm_count: int = 2,
        hold_sec: float = 2.0,
    ) -> None:
        self.confirm_window = max(1, int(confirm_window))
        self.confirm_count = max(1, int(confirm_count))
        self.hold_sec = max(0.0, float(hold_sec))
        self.history: Deque[str] = deque(maxlen=self.confirm_window)
        self.decided: str = 'NONE'
        self.decided_time_sec: Optional[float] = None

    def update(self, raw_label: str, now_sec: float) -> str:
        self.history.append(raw_label)

        for candidate in ('DIAMOND', 'LEFT', 'RIGHT'):
            if sum(1 for s in self.history if s == candidate) >= self.confirm_count:
                self.decided = candidate
                self.decided_time_sec = now_sec
                return self.decided

        if (
            self.decided != 'NONE'
            and self.decided_time_sec is not None
            and (now_sec - self.decided_time_sec) <= self.hold_sec
        ):
            return self.decided

        self.decided = 'NONE'
        self.decided_time_sec = None
        return 'NONE'

    def reset(self) -> None:
        self.history.clear()
        self.decided = 'NONE'
        self.decided_time_sec = None


class CameraSigns(Node):
    def __init__(self) -> None:
        super().__init__('camera_signs')

        # 入力ソース設定
        self.source_mode = str(
            self.declare_parameter('source_mode', 'ros_image').value
        ).strip().lower()
        self.topic = str(self.declare_parameter('image_topic', '/image_raw').value)
        self.compressed_topic = str(
            self.declare_parameter(
                'compressed_image_topic', '/image_raw/compressed'
            ).value
        )
        self.sign_topic = str(
            self.declare_parameter('sign_topic', '/sign_direction').value
        )
        self.motion_state_topic = str(
            self.declare_parameter(
                'motion_state_topic', '/motion_controller/state'
            ).value
        )

        # 直接カメラキャプチャ設定 (source_mode == 'camera')
        self.camera_index = int(self.declare_parameter('camera_index', 0).value)
        self.capture_width = int(self.declare_parameter('capture_width', 320).value)
        self.capture_height = int(self.declare_parameter('capture_height', 240).value)
        self.capture_fps = float(self.declare_parameter('capture_fps', 10.0).value)

        # 処理・判定パラメータ
        self.process_width = int(self.declare_parameter('process_width', 320).value)
        self.process_fps = float(self.declare_parameter('process_fps', 10.0).value)
        confirm_window = int(self.declare_parameter('confirm_window', 3).value)
        confirm_count = int(self.declare_parameter('confirm_count', 2).value)
        hold_sec = float(self.declare_parameter('hold_sec', 2.0).value)
        self.decider = DirectionDecider(
            confirm_window=confirm_window,
            confirm_count=confirm_count,
            hold_sec=hold_sec,
        )

        # 表示・軽量デバッグ配信パラメータ
        self.show_image = bool(self.declare_parameter('show_image', False).value)
        self.publish_debug_image = bool(
            self.declare_parameter('publish_debug_image', True).value
        )
        self.debug_image_topic = str(
            self.declare_parameter(
                'debug_image_topic', '/sign_debug/compressed'
            ).value
        )
        self.debug_fps = float(self.declare_parameter('debug_fps', 2.0).value)
        self.debug_jpeg_quality = int(
            self.declare_parameter('debug_jpeg_quality', 45).value
        )

        # 最新フレームのみ処理するための BEST_EFFORT + depth=1 QoS
        self.image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.bridge = None
        self.cap = None
        self.capture_timer = None
        self.last_frame = None
        self._last_process_ns: Optional[int] = None
        self._last_debug_ns: Optional[int] = None

        self.publisher = self.create_publisher(String, self.sign_topic, 10)
        self.debug_pub = (
            self.create_publisher(
                CompressedImage, self.debug_image_topic, self.image_qos
            )
            if self.publish_debug_image
            else None
        )
        self.motion_state_sub = self.create_subscription(
            String, self.motion_state_topic, self.on_motion_state, 10
        )

        if self.source_mode == 'camera':
            self._init_camera_capture()
        elif self.source_mode == 'ros_compressed':
            self.subscription = self.create_subscription(
                CompressedImage,
                self.compressed_topic,
                self.on_compressed_image,
                self.image_qos,
            )
        else:
            if self.source_mode != 'ros_image':
                self.get_logger().warning(
                    f"未知の source_mode='{self.source_mode}' のため 'ros_image' を使用します"
                )
            if CvBridge is None:
                raise RuntimeError(
                    "source_mode='ros_image' には cv_bridge が必要です"
                )
            self.bridge = CvBridge()
            self.subscription = self.create_subscription(
                Image, self.topic, self.on_image, self.image_qos
            )

        self.watchdog = self.create_timer(2.0, self.check_input)
        self.get_logger().info(
            f'CameraSigns 起動: mode={self.source_mode}, process_width={self.process_width}, '
            f'process_fps={self.process_fps:.1f} → {self.sign_topic}'
        )

    def _init_camera_capture(self) -> None:
        cap = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            cap = cv2.VideoCapture(self.camera_index)
        if not cap.isOpened():
            raise RuntimeError(f'カメラデバイス index={self.camera_index} を開けませんでした')

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.capture_width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.capture_height)
        cap.set(cv2.CAP_PROP_FPS, self.capture_fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap = cap

        period = 1.0 / max(1.0, self.process_fps)
        self.capture_timer = self.create_timer(period, self.on_camera_timer)

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _should_skip_process(self, now_ns: int) -> bool:
        if self.process_fps <= 0.0:
            return False
        min_interval_ns = int(1_000_000_000 / self.process_fps)
        if (
            self._last_process_ns is not None
            and (now_ns - self._last_process_ns) < min_interval_ns
        ):
            return True
        self._last_process_ns = now_ns
        return False

    def check_input(self) -> None:
        now = self.get_clock().now()
        if self.last_frame is None or (now - self.last_frame).nanoseconds > 2_000_000_000:
            source_name = (
                f'camera:{self.camera_index}'
                if self.source_mode == 'camera'
                else (
                    self.compressed_topic
                    if self.source_mode == 'ros_compressed'
                    else self.topic
                )
            )
            self.get_logger().warning(f'{source_name} の画像が届いていません')

    def on_motion_state(self, msg: String) -> None:
        if msg.data in ('TURNING', 'POST_TURN_SETTLE', 'GOAL_REACHED'):
            if self.decider.decided != 'NONE' or self.decider.history:
                self.decider.reset()

    def on_camera_timer(self) -> None:
        if self.cap is None:
            return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.get_logger().warning(
                'カメラフレームの取得に失敗しました', throttle_duration_sec=2.0
            )
            return
        now = self.get_clock().now()
        self.last_frame = now
        self._process_frame(frame, now.nanoseconds)

    def on_image(self, msg: Image) -> None:
        now = self.get_clock().now()
        self.last_frame = now
        if self._should_skip_process(now.nanoseconds):
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except (CvBridgeError, cv2.error) as error:
            self.get_logger().error(
                f'画像変換エラー ({msg.encoding}): {error}',
                throttle_duration_sec=2.0,
            )
            return

        self._process_frame(frame, now.nanoseconds)

    def on_compressed_image(self, msg: CompressedImage) -> None:
        now = self.get_clock().now()
        self.last_frame = now
        if self._should_skip_process(now.nanoseconds):
            return

        buf = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().error(
                '圧縮画像のデコードに失敗しました', throttle_duration_sec=2.0
            )
            return

        self._process_frame(frame, now.nanoseconds)

    def _process_frame(self, frame: np.ndarray, now_ns: int) -> None:
        raw_label, box, work_frame = detect_sign(
            frame, process_width=self.process_width
        )
        decided = self.decider.update(raw_label, now_ns * 1e-9)
        self.publisher.publish(String(data=decided))

        h, w = work_frame.shape[:2]
        self.get_logger().info(
            f'処理 {w}x{h} / raw={raw_label} / decided={decided}',
            throttle_duration_sec=1.0,
        )

        need_debug_pub = False
        if self.debug_pub is not None:
            if self.debug_fps <= 0.0:
                need_debug_pub = True
            else:
                min_debug_ns = int(1_000_000_000 / self.debug_fps)
                if (
                    self._last_debug_ns is None
                    or (now_ns - self._last_debug_ns) >= min_debug_ns
                ):
                    self._last_debug_ns = now_ns
                    need_debug_pub = True

        if self.show_image or need_debug_pub:
            display = work_frame.copy()
            if box is not None:
                x, y, bw, bh = box
                cv2.rectangle(display, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
            cv2.putText(
                display,
                f'raw:{raw_label} -> {decided}',
                (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )

            if need_debug_pub and self.debug_pub is not None:
                ok, encoded = cv2.imencode(
                    '.jpg',
                    display,
                    [int(cv2.IMWRITE_JPEG_QUALITY), self.debug_jpeg_quality],
                )
                if ok:
                    debug_msg = CompressedImage()
                    debug_msg.header.stamp = self.get_clock().now().to_msg()
                    debug_msg.format = 'jpeg'
                    debug_msg.data = encoded.tobytes()
                    self.debug_pub.publish(debug_msg)

            if self.show_image:
                cv2.imshow('Camera Signs', display)
                cv2.waitKey(1)

    def destroy_node(self) -> bool:
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = CameraSigns()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_image:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
