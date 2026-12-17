import math
from statistics import median

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from camera_qos import latest_qos

try:
    from tf2_ros import Buffer, TransformListener, TransformException
except ImportError:
    Buffer = None
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


def front_distance(scan, front_angle):
    # 車体幅内にある点だけを使い、正面の欠測時だけ探索角を広げる。
    center = []
    sector = []
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or distance <= 0 or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        offset = abs(math.remainder(angle - front_angle, math.tau))
        if offset > math.radians(15) or distance * math.sin(offset) > 0.088:
            continue
        forward = distance * math.cos(offset)
        sector.append(forward)
        if offset <= math.radians(5):
            center.append(forward)
    if not sector:
        return math.nan
    return median(center) if center else min(sector)


class FrontDistanceNode(Node):
    def __init__(self):
        super().__init__('front_distance_node')

        scan_topic = self.declare_parameter('scan_topic', '/scan').value
        front_deg = self.declare_parameter('front_angle_deg', 90.0, ParameterDescriptor(dynamic_typing=True)).value
        self.front_angle = math.radians(front_deg)
        self.use_tf = self.declare_parameter('use_tf', True).value
        self.last_diagnostic = None
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.buffer = None
        if self.use_tf and Buffer is not None:
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)

        self.distance_pub = self.create_publisher(Float32, '/dist_front', latest_qos())
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.on_scan, latest_qos()
        )
        self.get_logger().info(f'{scan_topic} の受信を待っています')

    def scan_forward(self, frame):
        if self.buffer is not None and frame:
            try:
                transform = self.buffer.lookup_transform(frame, self.base_frame, Time())
                q = transform.transform.rotation
                # 車体の前方向（+X）をスキャン座標に変換する。
                return math.atan2(2 * (q.x*q.y + q.w*q.z), 1 - 2 * (q.y*q.y + q.z*q.z))
            except TransformException:
                pass
        if self.use_tf:
            self.get_logger().warning(
                f'座標変換を取得できないため、正面を {math.degrees(self.front_angle):.1f} 度と仮定します。',
                throttle_duration_sec=10.0,
            )
        return self.front_angle

    def on_scan(self, scan):
        angle = self.scan_forward(scan.header.frame_id)
        distance_m = front_distance(scan, angle)
        self.distance_pub.publish(Float32(data=float(distance_m)))
        if not math.isfinite(distance_m):
            now = self.get_clock().now().nanoseconds
            if self.last_diagnostic is None or now - self.last_diagnostic >= 3_000_000_000:
                self.last_diagnostic = now
                readings = []
                for degrees in (0, 90, 180, 270):
                    value = front_distance(scan, math.radians(degrees))
                    label = f'{value * 100:.0f} cm' if math.isfinite(value) else '測距不能'
                    readings.append(f'{degrees}度={label}')
                self.get_logger().warning('方向別の距離　' + '、'.join(readings))
            self.get_logger().warning(
                f'正面 {math.degrees(angle):.1f} 度で測距できません。走行を停止します。'
                f' 測距範囲 {scan.range_min:.2f}～{scan.range_max:.2f} m',
                throttle_duration_sec=1.0,
            )
            return
        self.get_logger().info(
            f'正面 {math.degrees(angle):.1f} 度、壁まで {distance_m * 100:.1f} cm',
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = FrontDistanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
