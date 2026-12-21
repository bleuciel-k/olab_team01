"""ラズパイが配信する軽量 JPEG デバッグ画像 (/sign_debug/compressed) を PC で表示するノード。"""

from __future__ import annotations

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


class DebugViewer(Node):
    def __init__(self) -> None:
        super().__init__('sign_debug_viewer')
        self.debug_image_topic = str(
            self.declare_parameter(
                'debug_image_topic', '/sign_debug/compressed'
            ).value
        )
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.should_exit = False
        self.sub = self.create_subscription(
            CompressedImage, self.debug_image_topic, self.on_image, qos
        )
        self.get_logger().info(
            f'{self.debug_image_topic} を待機中 (ウィンドウ上で q キーで終了)'
        )

    def on_image(self, msg: CompressedImage) -> None:
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warning(
                'JPEG デコードに失敗しました', throttle_duration_sec=2.0
            )
            return
        cv2.imshow('Robot Sign Debug', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            self.should_exit = True


def main() -> None:
    rclpy.init()
    node = DebugViewer()
    try:
        while rclpy.ok() and not node.should_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
