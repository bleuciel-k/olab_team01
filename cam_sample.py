"""ROS 2 カメラ画像から迷路の標識を判別する。"""

from statistics import median

import cv2
from camera_node import run_camera


def has_arrow_head(profile):
    """左側の先端、幅広い矢じり、右側の一定幅の軸を確認する。"""
    width = len(profile)
    tip = median(profile[int(width * 0.04):int(width * 0.12)])
    head = max(profile[int(width * 0.15):int(width * 0.48)])
    shaft = profile[int(width * 0.60):int(width * 0.93)]
    tail = median(shaft)
    return (
        head > 0
        and tip <= head * 0.62
        and head >= max(profile) * 0.88
        and head * 0.18 <= tail <= head * 0.78
        and max(shaft) - min(shaft) <= head * 0.32
    )


def detect_sign(frame):
    """白地に黒い矢印またはひし形を探す。"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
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
        if not 0.001 * height * width <= area <= 0.50 * height * width:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if min(w, h) < 12 or x == 0 or y == 0 or x + w == width or y + h == height:
            continue

        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, 0.018 * perimeter, True)
        points = [
            ((px - x) / (w - 1), (py - y) / (h - 1))
            for px, py in polygon.reshape(-1, 2)
        ]
        left = [py for px, py in points if px < 0.12]
        right = [py for px, py in points if px > 0.88]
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
                return ('LEFT' if left_arrow else 'RIGHT'), box

        if len(points) == 4 and cv2.isContourConvex(polygon) and 0.65 <= w / h <= 1.55:
            top = min(points, key=lambda p: p[1])
            bottom = max(points, key=lambda p: p[1])
            if (
                len(left) == len(right) == 1
                and all(0.25 <= v <= 0.75 for v in (left[0], right[0], top[0], bottom[0]))
            ):
                return 'DIAMOND', box

    return 'NONE', None


def main():
    run_camera(detect_sign)


if __name__ == '__main__':
    main()
