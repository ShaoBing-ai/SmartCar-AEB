# -*- coding: utf-8 -*-
"""
决策层融合 demo —— 一个画面，三个感知，一个动作

这是整个项目的"脊柱"：
    感知层（三个模块，各自只说自己看到的）
        ├─ YOLO       → 行人 / 车辆 → TTC
        ├─ 传统 CV    → 红绿灯颜色
        └─ 传统 CV    → 斑马线
    决策层（decision_lib.Arbiter）
        └─ 仲裁 → 一个动作：BRAKE / STOP / SLOW / HOLD / GO

为什么要把它们合到一个窗口里跑？
    因为分开跑的时候，每个模块都"看起来能用"；
    合起来才会暴露真问题：谁先说话？同时说话听谁的？
    这一层不写出来，项目就还是三个作业，不是一个系统。

注意：屏幕上显示的 SAFE / WARN / TOO CLOSE 是**感知层的状态**，
      BRAKE / STOP / SLOW / HOLD / GO 才是**车的动作**。
      两套词混在一起是新手最容易犯的错，面试官一问就露馅。
"""

import os
import time
from collections import deque

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from ultralytics import YOLO

import tl_lib
import zebra_lib
import decision_lib
import serial_link
from track_lib import LightTracker
from demo09_ttc import TTCEstimator, COCO_IDS, SAT_RATIO

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL_PATH = os.path.join(ROOT, "code", "yolov8n.pt")

# 0 = 摄像头；填一张图片的路径 = 离线回放（调参时不用一直举着手机）
SOURCE = 0
INFER_SIZE = 416          # 416 比 640 快一倍多，行人检测够用
YOLO_CONF = 0.35

# 要不要把动作真的发到 Nano。
# 没插板子、或板子正被 Arduino 串口监视器占着时，会自动退化成"只打印"，不会报错。
USE_UART = True

ACTION_BGR = {
    "BRAKE": (0, 0, 255),     # 红
    "STOP": (0, 60, 255),     # 橙红
    "SLOW": (0, 200, 255),    # 黄
    "HOLD": (220, 120, 0),    # 蓝
    "GO": (0, 200, 0),        # 绿
}

VOTE_WINDOW = 10
VOTE_NEED = 6

# 贴脸判断的迟滞门限：进 0.90、出 0.70，且都要连续 4 帧确认
NEAR_ENTER = 0.90
NEAR_EXIT = 0.70
NEAR_NEED = 4


class NearLatch:
    """贴脸状态必须**锁存**，不能每帧重算。

    目标框高占比在门限上下浮动时，逐帧比较会让车"一脚刹车一脚油门"。
    正确做法：进 0.90 连续 4 帧就锁住，退到 0.70 以下连续 4 帧才放开。
    两个门限之间的这段空隙叫迟滞（hysteresis）。
    """

    def __init__(self, enter=NEAR_ENTER, exit_=NEAR_EXIT, need=NEAR_NEED):
        self.enter = enter
        self.exit = exit_
        self.need = need
        self.on = False
        self._cnt = 0

    def update(self, ratio):
        if ratio is None:      # 目标丢了：保持现状，交给 HOLD 逻辑
            return self.on
        if self.on:
            if ratio <= self.exit:
                self._cnt += 1
                if self._cnt >= self.need:
                    self.on, self._cnt = False, 0
            else:
                self._cnt = 0
        else:
            if ratio >= self.enter:
                self._cnt += 1
                if self._cnt >= self.need:
                    self.on, self._cnt = True, 0
            else:
                self._cnt = 0
        return self.on


class TTCFilter:
    """TTC 是测量值，进决策前必须过滤两样东西。

    问题 1：框高一跳，1/h 拟合就被带歪。
            YOLO 近距离时会从"全身框"突然变成"上半身框"，高度能腰斩。
            相邻帧高度变化超过 ±35% 就认为这帧不可信 —— 不喂给拟合，
            改走 TTCEstimator 已有的 coast（外推保持），一点都不浪费。

    问题 2：TTC 会回跳，比如 1.45s 突然变成 2.85s。
            看着像"危险解除"，可人其实还在往前走。
            做法是**非对称平滑**：下降立刻跟，上升慢慢跟（系数 0.12）。
            —— 危险要快，缓解要稳。音频压缩器和空调温控都是这个思路。
    """

    def __init__(self, max_jump=0.35, rise_alpha=0.12):
        self.max_jump = max_jump
        self.rise_alpha = rise_alpha
        self.last_h = None
        self.value = None

    def check_box(self, h):
        """这一帧的框高可信吗？不可信就返回 False。"""
        ok = True
        if self.last_h is not None:
            r = h / self.last_h
            if r > 1 + self.max_jump or r < 1 - self.max_jump:
                ok = False
        if ok:
            self.last_h = h
        return ok

    def smooth(self, ttc):
        if ttc is None:
            return None
        if self.value is None:
            self.value = ttc
        elif ttc < self.value:
            self.value = ttc                                      # 危险：立即跟
        elif ttc > self.value:
            self.value += (ttc - self.value) * self.rise_alpha    # 缓解：慢慢跟
        return self.value

    def reset(self):
        self.last_h = None
        self.value = None



_FONT_CACHE = {}


def _font(size):
    if size not in _FONT_CACHE:
        for p in (r"C:\Windows\Fonts\msyh.ttc",
                  r"C:\Windows\Fonts\simhei.ttf",
                  r"C:\Windows\Fonts\simsun.ttc"):
            if os.path.isfile(p):
                _FONT_CACHE[size] = ImageFont.truetype(p, size)
                break
        else:
            _FONT_CACHE[size] = ImageFont.load_default()
    return _FONT_CACHE[size]


def put_cn(img, text, org, size=18, color=(255, 255, 255)):
    """cv2.putText 只认识 ASCII，中文会全变成 ??????。用 PIL 补一个中文绘制。"""
    x, y = int(org[0]), int(org[1])
    font = _font(size)
    w = int(font.getlength(text)) + 6
    h = size + 8
    if y + h > img.shape[0] or x + w > img.shape[1]:
        return
    tile = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(tile)
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):   # 黑色描边
        d.text((3 + dx, 2 + dy), text, font=font, fill=(0, 0, 0, 255))
    d.text((3, 2), text, font=font, fill=(color[2], color[1], color[0], 255))
    arr = np.array(tile, dtype=np.float32)
    a = arr[:, :, 3:4] / 255.0
    bgr = arr[:, :, 2::-1]
    roi = img[y:y + h, x:x + w]
    roi[:] = (roi.astype(np.float32) * (1 - a) + bgr * a).astype(np.uint8)



class Vote:
    """最近 N 帧里有 M 帧说"有"，才对外说"有"。"""

    def __init__(self, window=VOTE_WINDOW, need=VOTE_NEED):
        self.q = deque(maxlen=window)
        self.need = need

    def update(self, flag):
        self.q.append(bool(flag))
        return sum(self.q) >= self.need


def put_text(img, text, org, scale=0.6, color=(255, 255, 255), thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0),
                thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color,
                thick, cv2.LINE_AA)


def main():
    model = YOLO(MODEL_PATH)

    is_image = isinstance(SOURCE, str) and os.path.isfile(SOURCE)
    if is_image:
        frame0 = cv2.imread(SOURCE)
        if frame0 is None:
            print("读不到图片：", SOURCE)
            return

        def read():
            return True, frame0.copy()

        def release():
            pass
    else:
        cap = cv2.VideoCapture(SOURCE)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        if not cap.isOpened():
            print("打不开摄像头，把 SOURCE 改成 0 或换一个序号试试")
            return
        read, release = cap.read, cap.release

    light_tracker = LightTracker()
    ttc_est = TTCEstimator()
    ttc_filt = TTCFilter()
    arb = decision_lib.Arbiter()
    vote = Vote()
    near = NearLatch()
    link = serial_link.UartLink(enabled=USE_UART)

    print("=" * 64)
    print("说明：BRAKE/STOP/SLOW/HOLD/GO 是车的动作；SAFE/WARN 是感知状态。")
    print("操作：q 或 Esc 退出。")
    print("=" * 64)

    n_frame = 0
    last_action = None
    last_sent = None
    last_tx_time = 0.0
    counter = {}
    t_start = time.time()

    while True:
        ok, frame = read()
        if not ok:
            print("读帧失败，退出")
            break
        now = time.monotonic()
        H, W = frame.shape[:2]
        n_frame += 1

        # ---------------- 感知 1：行人 / 车辆 → TTC ----------------
        res = model.predict(frame, imgsz=INFER_SIZE, conf=YOLO_CONF,
                            classes=COCO_IDS, verbose=False)[0]

        target = None
        for b in res.boxes:
            x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
            h = y2 - y1
            if h <= 0:
                continue
            if target is None or h > target["h"]:
                target = {
                    "box": (x1, y1, x2, y2),
                    "h": h,
                    "name": model.names[int(b.cls.item())],
                    "conf": float(b.conf.item()),
                }

        ratio = (target["h"] / H) if target is not None else None
        near.update(ratio)
        too_close = near.on and target is not None

        # 框高跳变这一帧不喂样本，让 TTC 走 coast（外推保持）
        box_ok = ttc_filt.check_box(target["h"]) if target is not None else True
        ttc_raw, mode = ttc_est.update(
            target["box"] if target else None, now,
            saturated=too_close or (not box_ok),
        )
        ttc = ttc_filt.smooth(ttc_raw)

        # ---------------- 感知 2：红绿灯 ----------------
        blobs = tl_lib.find_light_blobs(frame)
        trk = light_tracker.update(blobs)
        light = trk["color"] if trk else None
        if light is not None and trk["lost"] > 0:
            light = None  # 滑行中的颜色不作为决策依据，只用于显示

        # ---------------- 感知 3：斑马线 ----------------
        roi, roi_top = zebra_lib.split_roi(frame)
        cand, _, _ = zebra_lib.find_crossing(roi)
        zebra = vote.update(cand is not None)

        # ---------------- 决策 ----------------
        r = arb.update(
            light=light,
            zebra=zebra,
            ttc=ttc,
            too_close=too_close,
            target_seen=target is not None,
            now=now,
        )
        action = r["action"]
        color = ACTION_BGR.get(action, (255, 255, 255))
        counter[action] = counter.get(action, 0) + 1

        # ---------------- 画图 ----------------
        view = frame.copy()

        # 斑马线条 + ROI 线
        if cand is not None:
            zebra_lib.draw_bars(view, cand["bars"], dy=roi_top)
        cv2.line(view, (0, roi_top), (W, roi_top), (0, 200, 255), 1)

        # 红绿灯
        if trk is not None:
            lx1, ly1, lx2, ly2 = [int(v) for v in trk["box"]]
            lc = {"red": (0, 0, 255), "yellow": (0, 220, 255),
                  "green": (0, 220, 0)}.get(trk["color"], (200, 200, 200))
            cv2.rectangle(view, (lx1, ly1), (lx2, ly2), lc, 2)
            put_text(view, "light:%s" % trk["color"], (lx1, max(ly1 - 8, 12)),
                     0.55, lc)

        # 目标框
        if target is not None:
            tx1, ty1, tx2, ty2 = [int(v) for v in target["box"]]
            cv2.rectangle(view, (tx1, ty1), (tx2, ty2), (255, 180, 0), 2)
            tag = "%s %.2f" % (target["name"], target["conf"])
            if ttc is not None:
                tag += "  TTC %.2fs" % ttc
            put_text(view, tag, (tx1, max(ty1 - 8, 12)), 0.55, (255, 180, 0))

        # 顶部大字：车的动作
        cv2.rectangle(view, (0, 0), (W, 76), (0, 0, 0), -1)
        put_text(view, action, (14, 56), 1.6, color, 3)

        fps = n_frame / max(time.time() - t_start, 1e-6)
        put_text(view, "%.1f FPS" % fps, (W - 120, 30), 0.6, (200, 200, 200))

        info = "light=%s  zebra=%s  ttc=%s  target=%s  h=%s  near=%s" % (
            light or "-",
            "YES" if zebra else "no",
            ("%.2fs/%s" % (ttc, mode)) if ttc is not None else "-",
            target["name"] if target else "-",
            ("%.0f%%" % (ratio * 100)) if ratio is not None else "-",
            "ON" if near.on else "off",
        )
        put_text(view, info, (14, 96), 0.52, (220, 220, 220))
        put_cn(view, "理由：" + " + ".join(r["why"]), (14, 124), 18, color)

        cv2.imshow("SmartCar-AEB v4  fusion", view)

        # 动作变化时打一行日志
        if action != last_action:
            ttc_txt = ("%.2fs" % ttc) if ttc is not None else "-"
            if ttc_raw is not None and ttc is not None and abs(ttc - ttc_raw) > 0.05:
                ttc_txt += "(原始%.2fs)" % ttc_raw
            print("[动作] %-5s ← %s  | TTC=%s 灯=%s 斑马线=%s 目标=%s"
                  % (action, " + ".join(r["why"]), ttc_txt, light or "-",
                     "Y" if zebra else "n", target["name"] if target else "-"))
            last_action = action

        # 串口：动作变了立刻发；没变也每 0.2 秒重发一次（心跳）
        # Arduino 那边有 800ms 看门狗，收不到就自动停车——
        # 所以必须持续发，不能只在动作变化时发一次。
        now_tx = time.time()
        if action != last_sent or (now_tx - last_tx_time) >= 0.2:
            link.send(action)
            if action != last_sent:
                print("       TX> CMD " + action)
            last_sent = action
            last_tx_time = now_tx

        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            break

    link.close()
    release()
    cv2.destroyAllWindows()

    total = max(n_frame, 1)
    print()
    print(link.summary())
    print("总帧数 %d" % n_frame)
    for a in ("BRAKE", "STOP", "SLOW", "HOLD", "GO"):
        if a in counter:
            print("  %-5s %5d 帧  %5.1f%%" % (a, counter[a], 100.0 * counter[a] / total))
    print("动作共切换 %d 次" % arb.changes)


if __name__ == "__main__":
    main()
