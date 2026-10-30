import numpy as np
import cv2


def traffic_light_color(crop_bgr, min_pixels=30):
    """
    输入：一个红绿灯的裁剪图（BGR）
    输出：(判断结果, 各颜色像素数)
         判断结果是 "red" / "yellow" / "green" / "unknown"
    """
    if crop_bgr is None or crop_bgr.size == 0:
        return "unknown", {}

    hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)

    # 第一道闸：又亮又浓的像素才有资格参与投票（可以调200在测试一下）
    bright = (v > 120) & (s > 90)

    # 第二道闸：按色相分成三种灯
    masks = {
        "red":    (h <= 10) | (h >= 160),
        "yellow": (h >= 15) & (h <= 35),
        "green":  (h >= 40) & (h <= 90),
    }
    counts = {name: int(np.count_nonzero(bright & m)) for name, m in masks.items()}

    # 票数最多的那个胜出；但如果总票数太少，就承认"看不出来"
    best = max(counts, key=counts.get)
    if counts[best] < min_pixels:
        return "unknown", counts
    return best, counts


# ---------------- 下面是自测，不接摄像头也能跑 ----------------

def make_fake(color_bgr, bg=(30, 30, 30), size=(120, 60), r=None):
    img = np.full((size[1], size[0], 3), bg, np.uint8)
    if r is None:
        r = min(size) // 4
    cv2.circle(img, (size[0] // 2, size[1] // 2), r, color_bgr, -1)
    return img


CASES = [
    ("纯红灯泡",   make_fake((0, 0, 255)),       "red"),
    ("纯绿灯泡",   make_fake((0, 255, 0)),       "green"),
    ("纯黄灯泡",   make_fake((0, 255, 255)),     "yellow"),
    ("全灭（黑壳）", make_fake((10, 10, 10)),     "unknown"),
    ("白墙背景",   make_fake((255, 255, 255), bg=(255, 255, 255)), "unknown"),
    ("灰墙背景",   make_fake((128, 128, 128), bg=(128, 128, 128)), "unknown"),
    ("天空背景",   make_fake((255, 200, 150), bg=(255, 200, 150)), "unknown"),
    # ↓ 这三行是新加的，用来把"好阈值"和"坏阈值"区分开
    ("暗红灯 V=140", make_fake((0, 0, 140)), "red"),  # V=140，过得去 120，过不去 200
    ("暗黄灯 V=160", make_fake((0, 160, 160)), "yellow"),  # V=160，同理
    ("极暗红灯 V=90", make_fake((0, 0, 90)), "unknown"),  # 太暗了，应该认不出来
]



print(f"{'测试用例':<16}{'期望':<10}{'实际':<10}{'结论':<6}   票数")
print("-" * 78)
passed = 0
for name, img, expect in CASES:
    got, counts = traffic_light_color(img)
    ok = "✅" if got == expect else "❌"
    if got == expect:
        passed += 1
    print(f"{name:<16}{expect:<10}{got:<10}{ok:<6}   {counts}")

print("-" * 78)
print(f"通过 {passed}/{len(CASES)}")