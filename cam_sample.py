"""カメラ画像から矢印(LEFT/RIGHT)・ひし形(DIAMOND)をリアルタイム検出し、
認識した図形の輪郭を点(ドット)で囲んで画面表示しつつ /sign_direction を配信するノード (ROS 2 Jazzy)
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def detect_sign(
    image: np.ndarray,
) -> Tuple[str, Optional[Tuple[int, int, int, int]], Optional[np.ndarray], Optional[np.ndarray]]:
    """標識のラベル・外接矩形・輪郭・近似頂点を返す"""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, binary = cv2.threshold(
        blurred, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU
    )

    # 白い壁だけのときにノイズを誤検出しないよう明暗コントラストを確認する
    fg_pixels = gray[binary > 0]
    bg_pixels = gray[binary == 0]
    if fg_pixels.size == 0 or bg_pixels.size == 0:
        return "NONE", None, None, None
    if float(np.mean(bg_pixels)) - float(np.mean(fg_pixels)) < 40.0:
        return "NONE", None, None, None

    contours, _ = cv2.findContours(
        binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
    )

    height, width = gray.shape
    image_area = height * width

    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(contour)
        if not 0.002 * image_area <= area <= 0.50 * image_area:
            continue

        x, y, w, h = cv2.boundingRect(contour)

        # 画面の端で切れている候補は除外する
        if x == 0 or y == 0 or x + w == width or y + h == height:
            continue

        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
        vertices = polygon.reshape(-1, 2)
        box = (x, y, w, h)

        # ひし形 (DIAMOND) 判定
        if len(vertices) == 4 and cv2.isContourConvex(polygon):
            if not 0.65 <= w / h <= 1.55:
                continue

            points = [
                ((px - x) / max(1, w - 1), (py - y) / max(1, h - 1))
                for px, py in vertices
            ]
            top = min(points, key=lambda point: point[1])
            bottom = max(points, key=lambda point: point[1])
            left = min(points, key=lambda point: point[0])
            right = max(points, key=lambda point: point[0])

            if (
                0.25 <= top[0] <= 0.75
                and 0.25 <= bottom[0] <= 0.75
                and 0.25 <= left[1] <= 0.75
                and 0.25 <= right[1] <= 0.75
            ):
                return "DIAMOND", box, contour, vertices

        # 塗りつぶされた矢印 (7角形・非凸・横長) 判定
        if len(vertices) != 7 or cv2.isContourConvex(polygon) or w < h:
            continue

        mask = np.zeros((h, w), dtype=np.uint8)
        local_contour = contour.copy()
        local_contour[:, :, 0] -= x
        local_contour[:, :, 1] -= y
        cv2.drawContours(mask, [local_contour], -1, 255, cv2.FILLED)

        # 左右の先端付近と少し内側の黒ピクセル高さを比較して向きを判定する
        left_tip = cv2.countNonZero(mask[:, int(0.08 * w)])
        left_inner = cv2.countNonZero(mask[:, int(0.25 * w)])
        right_tip = cv2.countNonZero(mask[:, int(0.92 * w)])
        right_inner = cv2.countNonZero(mask[:, int(0.75 * w)])

        points_left = left_inner - left_tip >= 0.15 * h
        points_right = right_inner - right_tip >= 0.15 * h

        if points_left and not points_right:
            return "LEFT", box, contour, vertices
        if points_right and not points_left:
            return "RIGHT", box, contour, vertices

    return "NONE", None, None, None


def draw_dotted_outline(
    image: np.ndarray,
    contour: np.ndarray,
    vertices: Optional[np.ndarray],
    label: str,
    box: Tuple[int, int, int, int],
    dot_spacing_px: float = 10.0,
) -> None:
    """認識した矢印・ひし形の周囲を等間隔の点(ドット)で囲んで描画する"""
    color_map = {
        "LEFT": (0, 220, 0),      # 緑
        "RIGHT": (0, 220, 0),     # 緑
        "DIAMOND": (255, 180, 0), # 水色
    }
    dot_color = color_map.get(label, (0, 220, 0))

    pts = contour.reshape(-1, 2)
    if pts.shape[0] > 0:
        acc_dist = 0.0
        last_pt = pts[0]
        cv2.circle(image, (int(last_pt[0]), int(last_pt[1])), 3, dot_color, -1)

        for pt in pts[1:]:
            step = math.hypot(float(pt[0] - last_pt[0]), float(pt[1] - last_pt[1]))
            acc_dist += step
            last_pt = pt
            if acc_dist >= dot_spacing_px:
                cv2.circle(image, (int(pt[0]), int(pt[1])), 3, dot_color, -1)
                acc_dist = 0.0

    # 検出した角（頂点）を強調表示する
    if vertices is not None:
        for vx, vy in vertices:
            cv2.circle(image, (int(vx), int(vy)), 5, (0, 80, 255), -1)

    x, y, _, _ = box
    cv2.putText(
        image,
        f"DETECTED: {label}",
        (x, max(24, y - 10)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        dot_color,
        2,
        cv2.LINE_AA,
    )


class ImageSubscriber(Node):
    """カメラ画像を受信して標識認識・ドット囲み表示・トピック配信を行うノード"""

    def __init__(self) -> None:
        super().__init__("image_subscriber")

        self.declare_parameter("show_image", True)
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("sign_topic", "/sign_direction")

        self.show_image = bool(self.get_parameter("show_image").value)
        image_topic = str(self.get_parameter("image_topic").value)
        sign_topic = str(self.get_parameter("sign_topic").value)

        self.bridge = CvBridge()
        self.sign_publisher = self.create_publisher(String, sign_topic, 10)
        self.subscription = self.create_subscription(
            Image,
            image_topic,
            self.listener_callback,
            qos_profile_sensor_data,
        )

    def listener_callback(self, msg: Image) -> None:
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"Failed to convert image: {exc}")
            return

        label, box, contour, vertices = detect_sign(cv_image)

        result = String()
        result.data = label
        self.sign_publisher.publish(result)

        if self.show_image:
            if contour is not None and box is not None:
                draw_dotted_outline(cv_image, contour, vertices, label, box)

            status_color = (0, 255, 0) if label != "NONE" else (200, 200, 200)
            cv2.putText(
                cv_image,
                f"SIGN: {label}",
                (15, 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.85,
                status_color,
                2,
                cv2.LINE_AA,
            )
            cv2.imshow("Cam Image Raw", cv_image)
            cv2.waitKey(1)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImageSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_image:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
