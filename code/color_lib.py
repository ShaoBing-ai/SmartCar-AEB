import numpy as np
import cv2


def traffic_light_color(crop_bgr, min_pixels=30, v_min=120, s_min=90):
    """
    输入：一个红绿灯的裁剪图（BGR）
    输出：(判断结果, 各颜色票数)
         判断结果是 "red" / "yellow" / "green" / "unknown"

    三个参数是给现场标定用的：
      v_min      亮度门槛，太暗的像素不投票
      s_min      饱和度门槛，灰白色的东西不投票
      min_pixels 最少要多少票才算数，防误判
    """
    if crop_bgr is None or crop_bgr.size == 0:
        return "unknown", {}

    hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)

    bright = (v > v_min) & (s > s_min)

    masks = {
        "red":    (h <= 10) | (h >= 160),
        "yellow": (h >= 15) & (h <= 35),
        "green":  (h >= 40) & (h <= 90),
    }
    counts = {name: int(np.count_nonzero(bright & m)) for name, m in masks.items()}

    best = max(counts, key=counts.get)
    if counts[best] < min_pixels:
        return "unknown", counts
    return best, counts