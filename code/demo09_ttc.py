# -*- coding: utf-8 -*-
"""
单目 TTC v3 —— 加"外推保持"，修正判定优先级

v2 实测（2026-11-04，4 米外起步，正常步速）：
    TTC：23.88 → 11.97 → 6.38 → 4.61 → 3.96 → 3.42 → 贴脸
    单调、平滑、跟物理对得上 —— 拟合 1/h 这一步是对的。
    但仍然没出现黄色 WARN：
    3.42(SAFE) 之后框占比 82% → 99%，一步跨过了 SAT_RATIO=0.85，
    直接进 TOO CLOSE，TTC 判定被"贴脸兜底"抢先了。

v3 两个改动：
  (A) 判定优先级反过来：TTC 有效就先看 TTC，TTC 失效才用贴脸兜底。
  (B) TTC 滑行（外推保持）：框贴到画面边缘后像素高度不再增长，
      但目标其实还在靠近。用最后一次有效拟合的结果按时间线性外推，
      最多撑 HOLD_SEC 秒 —— 和跟踪器"滑行"是同一个思路。

物理边界（重要）：
    目标越近，像素高度越大，最后必然顶满画面。
    所以单目视觉 TTC 的有效量程约 **2~10 米**，再近就测不了了。
    真实车上这不是问题：超声波管 0~2 米，视觉管 2 米以外。
    —— 这就是多传感器融合存在的理由：每种传感器都有盲区。
"""

import os
import time

import cv2
import numpy as np
from ultralytics import YOLO

from track_lib import BoxTracker

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL_PATH = os.path.join(ROOT, "code", "yolov8n.pt")

TARGET_NAMES = {"person", "bicycle", "car", "motorcycle", "bus", "truck"}
COCO_IDS = [0, 1, 2, 3, 5, 7]

BRAKE_TTC = 1.5  # 秒：低于这个值，判定"必须刹车"
WARN_TTC = 3.0  # 秒：低于这个值，判定"预警"
SAT_RATIO = 0.85  # 框高超过画面高度的这个比例 → 视为"贴脸"
HOLD_SEC = 2.0  # TTC 滑行最多撑多久（匀速直走时外推是准的）


class TTCEstimator:
    """对 1/h 做直线拟合，求它归零的时刻 = 碰撞时间；失效时外推保持。"""

    def __init__(
        self, window_sec=2.0, min_samples=8, min_h=40, max_ttc=30.0, hold_sec=HOLD_SEC
    ):
        self.samples = []  # [(t, h), ...]
        self.window_sec = window_sec
        self.min_samples = min_samples
        self.min_h = min_h
        self.max_ttc = max_ttc
        self.hold_sec = hold_sec
        self.last_ttc = None
        self.last_t = None

    def reset(self):
        self.samples.clear()
        self.last_ttc = None
        self.last_t = None

    def _fit(self, t_now):
        if len(self.samples) < self.min_samples:
            return None
        ts = np.array([s[0] for s in self.samples], dtype=np.float64)
        inv = 1.0 / np.array([s[1] for s in self.samples], dtype=np.float64)
        a, b = np.polyfit(ts - ts[-1], inv, 1)  # 以"现在"为时间零点
        if a >= 0:  # 1/h 没在下降 = 没在靠近
            return None
        ttc = -b / a
        if ttc <= 0 or ttc > self.max_ttc:
            return None
        return float(ttc)

    def update(self, box, t_now, saturated=False):
        """返回 (ttc 或 None, 模式)；模式 = fit / coast / none。"""
        if box is None:
            self.reset()
            return None, "none"

        # 贴脸那一帧的高度是假的（被画面裁掉了），不能喂给拟合，
        # 也不能拿冻结的旧样本算出个"恒定不变"的 TTC 骗自己。
        fresh = False
        if not saturated:
            h = float(box[3] - box[1])
            if h >= self.min_h:
                self.samples.append((t_now, h))
                while self.samples and t_now - self.samples[0][0] > self.window_sec:
                    self.samples.pop(0)
                fresh = True

        # ---- 有新鲜数据：要么拟合出结果，要么承认"没在靠近" ----
        if fresh and len(self.samples) >= self.min_samples:
            ttc = self._fit(t_now)
            if ttc is not None:
                self.last_ttc, self.last_t = ttc, t_now
                return ttc, "fit"
            self.last_ttc = None  # 数据够了却算不出"在靠近" → 它是真的没在靠近
            return None, "none"

        # ---- 没有新鲜数据（贴脸了）：把上一次的结论按时间往前推 ----
        if self.last_ttc is not None and t_now - self.last_t <= self.hold_sec:
            t = self.last_ttc - (t_now - self.last_t)
            if t > 0.15:
                return t, "coast"

        return None, "none"


def decide(ttc, box, frame_h):
    """TTC 有效就以 TTC 为准；TTC 失效才退到贴脸兜底。"""
    if ttc is not None:
        if ttc < BRAKE_TTC:
            return "BRAKE", (0, 0, 255)
        if ttc < WARN_TTC:
            return "WARN", (0, 200, 255)
        return "SAFE", (0, 200, 0)
    if box is None:
        return "NO TARGET", (150, 150, 150)
    if box[3] - box[1] >= SAT_RATIO * frame_h:
        return "TOO CLOSE", (0, 0, 255)
    return "SAFE", (0, 200, 0)


def main():
    model = YOLO(MODEL_PATH)
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        print("打不开摄像头")
        return

    tracker = BoxTracker(max_lost=15, alpha=0.5)
    est = TTCEstimator(window_sec=2.0, min_samples=8, min_h=40)

    t0 = time.perf_counter()
    t_prev = t0
    fps = 30.0
    log_t = 0.0
    last_state = None

    print("操作：3~4 米外出发，正常步速（约 1 米/秒）走过来，一直走到贴近摄像头。")
    print("modes：fit=实测  coast=外推保持  none=测不出来。按 Esc 退出。\n")

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        now = time.perf_counter()
        dt = now - t_prev
        t_prev = now
        if dt > 1e-3:
            fps = 0.9 * fps + 0.1 * (1.0 / dt)

        res = model.predict(
            frame, imgsz=416, conf=0.35, classes=COCO_IDS, verbose=False
        )[0]

        boxes = []
        for b in res.boxes:
            if res.names[int(b.cls[0])] in TARGET_NAMES:
                boxes.append(tuple(int(v) for v in b.xyxy[0].tolist()))

        box = tracker.update(boxes)
        frame_h = frame.shape[0]
        saturated = box is not None and (box[3] - box[1]) >= SAT_RATIO * frame_h

        ttc, mode = est.update(box, now - t0, saturated=saturated)
        state, color = decide(ttc, box, frame_h)

        if box is not None:
            x1, y1, x2, y2 = box
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

        cv2.rectangle(frame, (0, 0), (frame.shape[1], 64), (0, 0, 0), -1)
        cv2.putText(frame, state, (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
        txt = "TTC %.2fs" % ttc if ttc is not None else "TTC --"
        cv2.putText(
            frame,
            "%s   %.0f FPS" % (txt, fps),
            (260, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (200, 200, 200),
            1,
        )

        cv2.imshow("SmartCar-AEB TTC v3", frame)

        if now - log_t > 0.4:
            log_t = now
            ttc_s = ("%.2f" % ttc) if ttc is not None else "  --"
            h_px = (box[3] - box[1]) if box is not None else 0
            mark = " <<<" if state != last_state else ""
            last_state = state
            print(
                "[TTC] %-9s ttc=%ss  h=%4dpx (%3.0f%%)  %-5s n=%d%s"
                % (
                    state,
                    ttc_s,
                    h_px,
                    100.0 * h_px / frame_h,
                    mode,
                    len(est.samples),
                    mark,
                )
            )

        if cv2.waitKey(1) & 0xFF == 27:
            break

    cap.release()
    cv2.destroyAllWindows()
    print("退出。")


if __name__ == "__main__":
    main()
