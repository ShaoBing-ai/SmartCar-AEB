def iou(a, b):
    """两个框的交并比，0 = 完全不重叠，1 = 完全重合"""
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    if inter == 0:
        return 0.0
    union = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
    return inter / float(union) if union > 0 else 0.0


class LightTracker:
    """红绿灯会丢帧，但它不会瞬移。
    所以：这一帧没看见，不代表灯没了 —— 沿用上一帧的位置和颜色，
    最多撑 max_lost 帧；超过才算目标消失。
    """

    def __init__(self, max_lost=15, alpha=0.5, match_iou=0.1):
        self.max_lost = max_lost
        self.alpha = alpha
        self.match_iou = match_iou
        self.box = None
        self.color = None
        self.lost = 0

    def update(self, blobs):
        # ---- 这一帧什么都没找到：开始"惯性滑行" ----
        if not blobs:
            if self.box is None:
                return None
            self.lost += 1
            if self.lost > self.max_lost:
                self.reset()
                return None
            return {"box": self.box, "color": self.color, "lost": self.lost}

        # ---- 有检测：只在上一帧附近找，找不到就滑行 ----
        if self.box is not None:
            x1, y1, x2, y2 = self.box
            w, h = x2 - x1, y2 - y1
            gate = (x1 - w // 2, y1 - h // 2, x2 + w // 2, y2 + h // 2)
            near = [b for b in blobs if iou(gate, b["box"]) > 0]
            if not near:
                self.lost += 1
                if self.lost > self.max_lost:
                    self.reset()
                    return None
                return {"box": self.box, "color": self.color, "lost": self.lost}
            best = max(near, key=lambda b: iou(self.box, b["box"]))
        else:
            best = blobs[0]

        # ---- 位置平滑一点，别让框每帧乱蹦 ----
        if self.box is None:
            self.box = best["box"]
        else:
            self.box = tuple(
                int(round(self.alpha * n + (1 - self.alpha) * o))
                for n, o in zip(best["box"], self.box)
            )

        self.color = best["color"]
        self.lost = 0
        return {"box": self.box, "color": self.color, "lost": 0}

    def reset(self):
        self.box = None
        self.color = None
        self.lost = 0


class BoxTracker:
    """通用单目标框跟踪（不带颜色），逻辑和 LightTracker 一样：
    门限 + 滑行 + 位置平滑。区别只是输入是 [(x1,y1,x2,y2), ...]，
    输出的框会一路"跟住"同一个目标，方便后面算它有多大、变多快。
    """

    def __init__(self, max_lost=15, alpha=0.5):
        self.max_lost = max_lost
        self.alpha = alpha
        self.box = None
        self.lost = 0

    def update(self, boxes):
        # ---- 已经在跟：只在上一帧附近找 ----
        if self.box is not None:
            x1, y1, x2, y2 = self.box
            w, h = x2 - x1, y2 - y1
            gate = (x1 - w // 2, y1 - h // 2, x2 + w // 2, y2 + h // 2)
            near = [b for b in boxes if iou(gate, b) > 0]
            if not near:
                self.lost += 1
                if self.lost > self.max_lost:
                    self.reset()
                    return None
                return self.box  # 滑行
            best = max(near, key=lambda b: iou(self.box, b))
        else:
            # ---- 还没在跟：从最显眼（面积最大）的那个开始跟 ----
            if not boxes:
                return None
            best = max(boxes, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
            self.box = tuple(best)
            self.lost = 0
            return self.box

        a = self.alpha
        self.box = tuple(
            int(round(a * n + (1 - a) * o)) for n, o in zip(best, self.box)
        )
        self.lost = 0
        return self.box

    def reset(self):
        self.box = None
        self.lost = 0