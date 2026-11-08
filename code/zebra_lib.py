"""斑马线检测库。

v1（find_bars）：用"外接矩形"判断白块是不是细长。
    ——斜条纹套上正着摆的方框几乎成了正方形，elong≈1、fill≈0.1 全被淘汰；
      而一整块白纸完美通过。方向正好搞反了。

v2（find_crossing）：最小外接矩形 + "一组平行的白条"。
    minAreaRect 跟着条纹一起转，斜着放也能量出真实的 200×22。
    再把方向一致的白条收成一组，数量 ≥ 4 才算斑马线。
"""

import cv2
import numpy as np

# 只看画面下半部分。斑马线在车前的地面上，不会出现在天上。
ROI_TOP_RATIO = 0.45


# ---------------------------------------------------------------- 公共部分

def split_roi(frame_bgr, top_ratio=ROI_TOP_RATIO):
    """把画面切成"上部（天空/远景）"和"下部 ROI（地面）"，返回 (roi, roi_top)。"""
    h = frame_bgr.shape[0]
    top = int(h * top_ratio)
    return frame_bgr[top:, :], top


def build_white_mask(roi_bgr, v_min=150, s_max=70):
    """白色掩膜：亮度足够高、饱和度足够低。

    斑马线的白漆：亮、几乎没颜色 → V 高、S 低。
    阴影里的灰色马路：V 中等，S 也低 → 靠 V 门槛剔除。
    """
    hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    _h, s, v = cv2.split(hsv)
    mask = ((v > v_min) & (s < s_max)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return mask


# ---------------------------------------------------------------- v1 留档

def find_bars(roi_bgr, v_min=150, s_max=70,
              min_area=600, min_elong=1.5, min_fill=0.40):
    """【v1，留作对照】用**外接矩形**判断白块，返回 (bars, mask)。

    缺陷记录：外接矩形是"正着摆"的，斜条纹套上去几乎是个正方形，
    elong≈1、fill≈0.1，全部被过滤；反过来一整块白纸却完美通过。
    """
    mask = build_white_mask(roi_bgr, v_min, s_max)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    bars = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if w <= 0 or h <= 0:
            continue
        elong = max(w, h) / float(min(w, h))
        fill = area / float(w * h)
        if elong < min_elong or fill < min_fill:
            continue
        bars.append({
            "box": (x, y, x + w, y + h),
            "area": area,
            "elong": elong,
            "fill": fill,
            "w": w,
            "h": h,
        })

    bars.sort(key=lambda b: b["area"], reverse=True)
    return bars, mask


# ---------------------------------------------------------------- v2 核心

def ang_diff(a, b):
    """两个方向角的差，结果落在 0~90（角度本身是模 180 的）。"""
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def bars_oriented(roi_bgr, v_min=150, s_max=70,
                  min_area=300, min_elong=2.5, min_fill=0.50):
    """用**最小外接矩形**找细长白块，返回 (bars, mask, stats)。

    bars 里每项：
        rect   ((cx, cy), (w, h), angle)   minAreaRect 原样，画框用
        box    (x1, y1, w, h)              正着摆的外接框
        len    长边像素
        wid    短边像素（条纹有多粗）
        theta  长边方向，0~180 度
        area   轮廓面积
        elong  长宽比
        fill   面积 / (len*wid)，规则矩形接近 1

    stats 是"漏斗"：每一关各剩多少。调参靠它，不靠猜。
    """
    mask = build_white_mask(roi_bgr, v_min, s_max)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    stats = {"contours": len(cnts), "area": 0, "elong": 0, "fill": 0, "bars": 0}
    bars = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        stats["area"] += 1

        rect = cv2.minAreaRect(c)
        (cx, cy), (rw, rh), ang = rect
        if rw < 1 or rh < 1:
            continue
        length, width = max(rw, rh), min(rw, rh)
        elong = length / float(width)
        if elong < min_elong:
            continue
        stats["elong"] += 1

        fill = area / float(rw * rh)
        if fill < min_fill:
            continue
        stats["fill"] += 1

        # 长边的方向。rw >= rh 时长边就是 angle 方向，否则差 90 度。
        theta = ang if rw >= rh else ang + 90.0
        bars.append({
            "rect": rect,
            "box": cv2.boundingRect(c),
            "len": length,
            "wid": width,
            "theta": theta % 180.0,
            "area": area,
            "elong": elong,
            "fill": fill,
        })

    bars.sort(key=lambda b: b["len"], reverse=True)
    stats["bars"] = len(bars)
    return bars, mask, stats


def select_group(bars, ang_tol=20.0, len_keep=0.25):
    """挑出"方向一致、长度不差太远"的一大组白条。

    做法很土但可靠：拿每一根当种子，把和它方向相近的都收进来，
    最后留下成员最多的那一组。这样即使画面里还有别的东西
    （横着的白边、竖着的栏杆），也不会把斑马线那一组稀释掉。
    """
    if len(bars) < 2:
        return list(bars)

    best = []
    for seed in bars:
        g = [b for b in bars if ang_diff(b["theta"], seed["theta"]) <= ang_tol]
        if len(g) > len(best):
            best = g

    if len(best) < 2:
        return best

    lens = np.array([b["len"] for b in best], dtype=np.float32)
    base_l = float(np.median(lens))
    return [b for b in best if b["len"] >= len_keep * base_l]


def find_crossing(roi_bgr, v_min=150, s_max=70, min_area=300,
                  min_elong=2.5, min_fill=0.50, min_stripes=4, ang_tol=20.0):
    """在 ROI 里找斑马线，返回 (candidate, mask, stats)。

    判据：找到 >= min_stripes 根"方向一致"的细长白条。
    candidate 为 None 表示没找到；否则 dict：
        stripes  这一组的条数
        bars     这一组白条本身（画框用）
        box      它们的总外接框 (x1, y1, x2, y2)，相对 ROI
        theta    这一组的平均方向
    """
    bars, mask, stats = bars_oriented(roi_bgr, v_min, s_max,
                                      min_area, min_elong, min_fill)
    group = select_group(bars, ang_tol=ang_tol)
    stats["group"] = len(group)
    if len(group) < min_stripes:
        return None, mask, stats

    x1 = min(b["box"][0] for b in group)
    y1 = min(b["box"][1] for b in group)
    x2 = max(b["box"][0] + b["box"][2] for b in group)
    y2 = max(b["box"][1] + b["box"][3] for b in group)

    cand = {
        "stripes": len(group),
        "bars": group,
        "box": (x1, y1, x2, y2),
        "theta": float(np.mean([b["theta"] for b in group])),
    }
    return cand, mask, stats


# ---------------------------------------------------------------- 画图

def draw_bars(view, bars, dy=0, color=(0, 255, 0), thickness=2):
    """把每根白条的最小外接矩形画出来（dy 是 ROI 在整帧里的纵向偏移）。"""
    for b in bars:
        pts = cv2.boxPoints(b["rect"])
        pts = np.int32(pts) + np.array([0, dy], dtype=np.int32)
        cv2.polylines(view, [pts], True, color, thickness, cv2.LINE_AA)
