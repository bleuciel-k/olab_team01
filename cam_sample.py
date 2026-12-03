"""白い壁面の黒い矢印 (LEFT / RIGHT) とひし形 (DIAMOND) を検出するカメラノード (ROS 2 Jazzy)

- /image_raw を受信してリアルタイム表示する（元の cam_sample.py と同じ QoS=10 を使用）
- 認識した矢印・ひし形の輪郭を点（ドット）で囲んで画面に表示する
- 認識結果 ("LEFT", "RIGHT", "DIAMOND", "NONE") を /sign_direction に配信する
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class BlackSignDetector:
    """白い壁上の黒い矢印 (LEFT/RIGHT) とひし形 (DIAMOND) を形状プロファイルで判定する"""

    def __init__(
        self,
        black_threshold: int = 100,
        min_contrast: float = 35.0,
        min_area_ratio: float = 0.002,
        max_area_ratio: float = 0.45,
        roi_margin_ratio: float = 0.05,
    ) -> None:
        self.black_threshold = black_threshold
        self.min_contrast = min_contrast
        self.min_area_ratio = min_area_ratio
        self.max_area_ratio = max_area_ratio
        self.roi_margin_ratio = roi_margin_ratio
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))

    def detect(
        self, bgr_image: np.ndarray
    ) -> Tuple[str, Optional[Tuple[int, int, int, int]], Optional[np.ndarray]]:
        """(ラベル, 外接矩形, 描画用ポリゴン頂点) を返す"""
        img_h, img_w = bgr_image.shape[:2]
        mx = int(img_w * self.roi_margin_ratio)
        my = int(img_h * self.roi_margin_ratio)
        roi = bgr_image[my : img_h - my, mx : img_w - mx]
        roi_h, roi_w = roi.shape[:2]
        roi_area = float(roi_h * roi_w)

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # 暗い画素だけを直接抽出する（白い壁のみの誤検出を防ぐ）
        _, binary = cv2.threshold(
            blurred, self.black_threshold, 255, cv2.THRESH_BINARY_INV
        )
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, self._kernel, iterations=1)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, self._kernel, iterations=1)

        contours, _ = cv2.findContours(
            binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        min_area = self.min_area_ratio * roi_area
        max_area = self.max_area_ratio * roi_area

        for cnt in sorted(contours, key=cv2.contourArea, reverse=True):
            area = float(cv2.contourArea(cnt))
            if area < min_area or area > max_area:
                continue

            bx, by, bw, bh = cv2.boundingRect(cnt)
            if bw < 16 or bh < 16:
                continue

            # ROIの端に接して切れている輪郭は除外する
            if bx <= 2 or by <= 2 or (bx + bw) >= (roi_w - 2) or (by + bh) >= (roi_h - 2):
                continue

            aspect = bw / float(bh)
            if aspect < 0.55 or aspect > 3.5:
                continue

            # 候補領域の局所コントラスト確認（周囲の白い壁より十分暗いか）
            pad = 6
            px1 = max(0, bx - pad)
            py1 = max(0, by - pad)
            px2 = min(roi_w, bx + bw + pad)
            py2 = min(roi_h, by + bh + pad)

            local_mask = np.zeros((bh, bw), dtype=np.uint8)
            shifted = cnt - np.array([[[bx, by]]])
            cv2.drawContours(local_mask, [shifted], -1, 255, cv2.FILLED)

            fg_vals = gray[by : by + bh, bx : bx + bw][local_mask > 0]
            bg_patch = gray[py1:py2, px1:px2]
            bg_vals = bg_patch[bg_patch > self.black_threshold]
            if fg_vals.size == 0 or bg_vals.size == 0:
                continue
            if float(np.mean(bg_vals)) - float(np.mean(fg_vals)) < self.min_contrast:
                continue

            label = self._classify_mask(cnt, local_mask, area, bw, bh)
            if label != "NONE":
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.015 * peri, True).reshape(-1, 2)
                approx[:, 0] += mx
                approx[:, 1] += my
                full_box = (bx + mx, by + my, bw, bh)
                return label, full_box, approx

        return "NONE", None, None

    @staticmethod
    def _classify_mask(
        cnt: np.ndarray, mask: np.ndarray, area: float, bw: int, bh: int
    ) -> str:
        """黒い図形マスクから DIAMOND / LEFT / RIGHT を頂点数に依存せず判定する"""
        # 上下対称性チェック（矢印・ひし形はいずれも上下におおむね対称）
        top_half = float(np.count_nonzero(mask[: bh // 2, :]))
        bot_half = float(np.count_nonzero(mask[bh - bh // 2 :, :]))
        if max(top_half, bot_half) == 0.0:
            return "NONE"
        if min(top_half, bot_half) / max(top_half, bot_half) < 0.62:
            return "NONE"

        extent = area / float(bw * bh)
        hull_area = float(cv2.contourArea(cv2.convexHull(cnt)))
        solidity = area / hull_area if hull_area > 0.0 else 0.0

        # 列ごとの縦幅プロファイル（0.0〜1.0 に正規化）
        col_spans = np.zeros(bw, dtype=np.float32)
        for col in range(bw):
            ys = np.nonzero(mask[:, col])[0]
            if ys.size > 0:
                col_spans[col] = float(ys[-1] - ys[0] + 1) / float(bh)

        edge_w = max(2, int(0.10 * bw))
        left_edge = float(np.mean(col_spans[:edge_w]))
        right_edge = float(np.mean(col_spans[-edge_w:]))

        left_mid = float(np.mean(col_spans[int(0.15 * bw) : int(0.42 * bw)]))
        right_mid = float(np.mean(col_spans[int(0.58 * bw) : int(0.85 * bw)]))

        max_span = float(np.max(col_spans))
        wide_cols = np.where(col_spans >= 0.85 * max_span)[0]
        wide_center = float(np.mean(wide_cols)) / float(max(1, bw - 1)) if wide_cols.size > 0 else 0.5

        # 1. ひし形 (DIAMOND): 凸図形・外接矩形充填率 ~0.5・左右対称・両端が尖る
        aspect = bw / float(bh)
        if (
            0.65 <= aspect <= 1.55
            and solidity >= 0.84
            and 0.36 <= extent <= 0.65
            and 0.40 <= wide_center <= 0.60
            and left_edge < 0.45
            and right_edge < 0.45
        ):
            return "DIAMOND"

        # 2. ブロック矢印 (➡ / ⬅): 矢じりの羽根側が広く、先端が細く尖り、反対側に細い軸がある
        if aspect >= 0.80:
            # 右向きブロック矢印: 広い部分が右寄り、右端が尖る、左半分が軸で細い
            if wide_center >= 0.52 and right_edge < 0.48 and left_mid < 0.75:
                return "RIGHT"
            # 左向きブロック矢印: 広い部分が左寄り、左端が尖る、右半分が軸で細い
            if wide_center <= 0.48 and left_edge < 0.48 and right_mid < 0.75:
                return "LEFT"

            # 三角形矢印 (▶ / ◀): 片方の端が広く、反対側の端が尖る
            if left_edge > 0.60 and right_edge < 0.38:
                return "RIGHT"
            if right_edge > 0.60 and left_edge < 0.38:
                return "LEFT"

        return "NONE"


def draw_dotted_outline(
    image: np.ndarray,
    vertices: np.ndarray,
    label: str,
    box: Tuple[int, int, int, int],
    dot_spacing_px: float = 10.0,
) -> None:
    """認識した矢印・ひし形の周囲を点（ドット）で囲んで表示する"""
    dot_color = (255, 180, 0) if label == "DIAMOND" else (0, 230, 0)

    n = len(vertices)
    if n >= 2:
        for i in range(n):
            p1 = vertices[i]
            p2 = vertices[(i + 1) % n]
            dx = float(p2[0] - p1[0])
            dy = float(p2[1] - p1[1])
            seg_len = math.hypot(dx, dy)
            steps = max(1, int(seg_len // dot_spacing_px))
            for s in range(steps):
                t = s / float(steps)
                px = int(round(p1[0] + dx * t))
                py = int(round(p1[1] + dy * t))
                cv2.circle(image, (px, py), 3, dot_color, -1)

        # 頂点をオレンジの大きめの点で強調する
        for vx, vy in vertices:
            cv2.circle(image, (int(vx), int(vy)), 5, (0, 100, 255), -1)

    x, y, _, _ = box
    cv2.putText(
        image,
        f"DETECTED: {label}",
        (x, max(24, y - 10)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        dot_color,
        2,
        cv2.LINE_AA,
    )


class CameraSignNode(Node):
    """カメラ映像のリアルタイム表示と黒い矢印・ひし形認識を行うノード"""

    def __init__(self) -> None:
        super().__init__("image_subscriber")

        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("sign_topic", "/sign_direction")
        self.declare_parameter("show_image", True)
        self.declare_parameter("black_threshold", 100)
        self.declare_parameter("min_contrast", 35.0)

        image_topic = str(self.get_parameter("image_topic").value)
        sign_topic = str(self.get_parameter("sign_topic").value)
        self.show_image = bool(self.get_parameter("show_image").value)
        black_threshold = int(self.get_parameter("black_threshold").value)
        min_contrast = float(self.get_parameter("min_contrast").value)

        self.bridge = CvBridge()
        self.detector = BlackSignDetector(
            black_threshold=black_threshold,
            min_contrast=min_contrast,
        )

        self.sign_pub = self.create_publisher(String, sign_topic, 10)
        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            10,
        )
        self.get_logger().info(
            f"CameraSignNode started (image={image_topic}, sign={sign_topic}, "
            f"black_threshold={black_threshold})"
        )

    def image_callback(self, msg: Image) -> None:
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(f"Failed to convert image: {exc}")
            return

        label = "NONE"
        box = None
        vertices = None
        try:
            label, box, vertices = self.detector.detect(cv_image)
        except Exception as exc:
            self.get_logger().warning(
                f"Detection error: {exc}", throttle_duration_sec=2.0
            )

        out = String()
        out.data = label
        self.sign_pub.publish(out)

        if self.show_image:
            if box is not None and vertices is not None:
                draw_dotted_outline(cv_image, vertices, label, box)

            text_color = (0, 255, 0) if label != "NONE" else (200, 200, 200)
            cv2.putText(
                cv_image,
                f"SIGN: {label}",
                (15, 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.85,
                text_color,
                2,
                cv2.LINE_AA,
            )
            cv2.imshow("Cam Image Raw", cv_image)
            cv2.waitKey(1)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraSignNode()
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
