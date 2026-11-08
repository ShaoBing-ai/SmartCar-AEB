"""斑马线 · 第 2 步（v2.1）：一组平行的白条 + 时间平滑。

相对 v1 改了三处：
    1. 形状判断用**最小外接矩形**（跟着条纹转），斜着放也能量出真实长宽；
    2. 判据从"单根白条"升级成"**一组方向一致的白条**，数量 >= 4"；
    3. 加**时间平滑**：单帧结果在门槛附近必然抖，用最近 10 帧投票定论。

屏幕上会打一个"漏斗"，告诉你每根白条在哪一关被淘汰：
    轮廓 → 面积 → 长宽比 → 填充率 → 分组
调参就靠这个漏斗，不靠猜。

窗口：
    Zebra step2  检测结果（绿框 = 参与判定的白条）
    white mask   白掩膜（先看这个：条纹清不清楚、有没有断）
"""

import collections
import time

import cv2

from zebra_lib import draw_bars, find_bars, find_crossing, split_roi

# 0 = 摄像头；填图片路径 = 离线回放
SOURCE = 0
IS_FILE = isinstance(SOURCE, str)

MIN_STRIPES = 4
VOTE_WINDOW = 10      # 最近 10 帧
VOTE_NEED = 6         # 里��� >= 6 帧判"有斑马线"，才对外输出"有"
WIN_MAIN = "Zebra step2"


class Vote:
    """滑窗投票：单帧抖动不进决策。跟红绿灯那边用的是同一招。"""

    def __init__(self, window=VOTE_WINDOW, need=VOTE_NEED):
        self.win = collections.deque(maxlen=window)
        self.need = need

    def update(self, flag):
        self.win.append(bool(flag))
        return sum(self.win) >= self.need

    def reset(self):
        self.win.clear()


def open_source():
    if IS_FILE:
        img = cv2.imread(SOURCE)
        if img is None:
            print("读不到图片：", SOURCE)
            return None, None
        return None, img
    cap = cv2.VideoCapture(SOURCE)
    if not cap.isOpened():
        print("打不开摄像头")
        return None, None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cap, None


def main():
    cap, still = open_source()
    if cap is None and still is None:
        return

    vote = Vote()
    prev_t = time.time()
    last_print = 0.0
    fps = 0.0

    while True:
        if still is not None:
            frame = still.copy()
        else:
            ok, frame = cap.read()
            if not ok:
                break

        roi, roi_top = split_roi(frame)
        cand, mask, st = find_crossing(roi, min_stripes=MIN_STRIPES)
        old_bars, _ = find_bars(roi)          # 只用来在屏幕上做对比
        raw = cand is not None
        stable = vote.update(raw)

        now = time.time()
        dt = now - prev_t
        prev_t = now
        if dt > 1e-6:
            fps = 0.9 * fps + 0.1 * (1.0 / dt)

        # ---------------- 主画面 ----------------
        view = frame.copy()
        cv2.line(view, (0, roi_top), (view.shape[1] - 1, roi_top), (0, 220, 255), 1)
        cv2.putText(view, "ROI", (6, roi_top - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1, cv2.LINE_AA)

        if cand is not None:
            draw_bars(view, cand["bars"], dy=roi_top)

        if stable:
            head, head_color = "ZEBRA", (0, 255, 0)
        else:
            head, head_color = "NO ZEBRA", (0, 0, 255)

        cv2.rectangle(view, (0, 0), (view.shape[1], 40), (0, 0, 0), -1)
        cv2.putText(view, head, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, head_color, 2, cv2.LINE_AA)
        cv2.putText(view, "%.1f FPS" % fps, (view.shape[1] - 118, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.62, (200, 255, 0), 2, cv2.LINE_AA)

        lines = [
            "raw   = %s" % ("YES" if raw else "no"),
            "vote  = %s (%d/%d)" % ("YES" if stable else "no",
                                    sum(vote.win), len(vote.win)),
            "v1    = %d" % len(old_bars),
            "funnel %d>%d>%d>%d>%d" % (st["contours"], st["area"], st["elong"],
                                       st["fill"], st["group"]),
            "theta = %.0f" % (cand["theta"] if cand else -1),
        ]
        for i, t in enumerate(lines):
            cv2.putText(view, t, (10, 62 + i * 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)

        cv2.imshow(WIN_MAIN, view)
        cv2.imshow("white mask", mask)

        # 每秒打印一次漏斗，方便贴出来看
        if now - last_print >= 1.0:
            last_print = now
            print("[斑马线] raw=%-3s vote=%-3s | 轮廓%d > 面积%d > 长宽比%d > 填充%d > 分组%d"
                  % ("YES" if raw else "no", "YES" if stable else "no",
                     st["contours"], st["area"], st["elong"], st["fill"], st["group"]))

        key = cv2.waitKey(0 if still is not None else 1) & 0xFF
        if key in (27, ord("q")):
            break

    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
