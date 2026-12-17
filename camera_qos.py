from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


def latest_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
    )
