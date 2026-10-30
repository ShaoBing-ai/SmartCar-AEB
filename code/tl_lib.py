import cv2
import numpy as np

COLOR_BGR = {
    "red":    (0, 0, 255),
    "yellow": (0, 255, 255),
    "green":  (0, 255, 0),
}


def _split_hue(h):
    """按色相把像素分成红/黄/绿三组"""
    return {
        "red":    (h <= 12) | (h >= 165),
        "yellow": (h >= 18) & (h <= 35),
        "green":  (h >= 45) & (h <= 95),
    }


def build_bright_mask(frame_bgr, v_min=140, s_min=100):
    """调试用：把"又亮又鲜艳"的像素涂成它对应的颜色，其余全黑。
    这张图就是算法眼里的世界，调参全靠它。"""
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    bright = (s > s_min) & (v > v_min)
    out = np.zeros_like(frame_bgr)
    for color, hmask in _split_hue(h).items():
        out[bright & hmask] = COLOR_BGR[color]
    return out


def find_light_blobs(frame_bgr, min_area=200, v_min=140, s_min=100,
                     min_fill=0.35, ar_lo=0.5, ar_hi=2.0):
    """在一整帧里找"像交通灯亮着的色块"，按面积从大到小返回。

    每个结果：color / box / area / fill(填充度) / circ(圆度)
    """
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    bright = (s > s_min) & (v > v_min)

    k_open = np.ones((5, 5), np.uint8)    # 去掉零星噪点
    k_close = np.ones((15, 15), np.uint8)  # 把点阵的洞和碎块一起糊上 

    blobs = []
    for color, hmask in _split_hue(h).items():
        mask = ((bright & hmask).astype(np.uint8)) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < min_area:              # 太小 → 远处噪点
                continue
            x, y, w, hh = cv2.boundingRect(c)
            if hh == 0:
                continue
            if not (ar_lo <= w / float(hh) <= ar_hi):   # 长宽比 → 不像灯
                continue
            fill = area / float(w * hh)
            if fill < min_fill:              # 太细长/太镂空 → 不像灯
                continue
            per = cv2.arcLength(c, True)
            circ = 4.0 * np.pi * area / (per * per) if per > 0 else 0.0
            blobs.append({
                "color": color,
                "box": (x, y, x + w, y + hh),
                "area": int(area),
                "fill": round(float(fill), 3),
                "circ": round(float(circ), 3),
            })

    blobs.sort(key=lambda b: b["area"], reverse=True)
    return blobs