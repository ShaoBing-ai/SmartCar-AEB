import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

from color_lib import traffic_light_color

ROOT = Path(__file__).resolve().parent.parent
model = YOLO(str(ROOT / "code" / "yolov8n.pt"))

TL_CLASS = 9
SOURCE = 0
IS_FILE = isinstance(SOURCE, str)

WINDOW = 10        # 看最近 10 帧
NEED = 4           # 其中 6 帧说法一致才认--------更改为4帧
SAFE_FRAMES = 2    # 危险信号连出 2 帧就直接生效（刹车不能等投票）

DEC_COLOR = {
    "STOP":     (0, 0, 255),
    "SLOW":     (0, 255, 255),
    "GO":       (0, 255, 0),
    "UNKNOWN":  (160, 160, 160),
    "NO LIGHT": (160, 160, 160),
}


class Stabilizer:
    """把抖来抖去的原始决策，变成稳定的决策"""

    def __init__(self):
        self.hist = []            # 最近 WINDOW 帧的原始决策
        self.stable = "NO LIGHT"  # 当前对外输出的稳定决策
        self.danger_run = 0       # 连续危险帧计数

    def push(self, raw):
        # ---- 快车道：危险信号不等投票 ----
        if raw == "STOP":
            self.danger_run += 1
        else:
            self.danger_run = 0

        if self.danger_run >= SAFE_FRAMES:
            if self.stable != "STOP":
                self.stable = "STOP"
                self.hist.clear()   # 清空记忆，松开时重新攒
            return self.stable

        # ---- 慢车道：普通信号走滑窗投票 ----
        self.hist.append(raw)
        if len(self.hist) > WINDOW:
            self.hist.pop(0)

        if len(self.hist) < WINDOW:
            return self.stable      # 样本不够，先维持原判

        counts = {}
        for d in self.hist:
            counts[d] = counts.get(d, 0) + 1
        best, n = max(counts.items(), key=lambda kv: kv[1])
        if n >= NEED:
            self.stable = best
        return self.stable          # 没达到票数就保持不动


cap = cv2.VideoCapture(SOURCE)
if not IS_FILE and not cap.isOpened():
    raise SystemExit("摄像头打不开：检查是否被占用")

still = None
if IS_FILE:
    still = cv2.imread(SOURCE)
    if still is None:
        raise SystemExit(f"图片读不进来：{SOURCE}")

stab = Stabilizer()
fps = 0.0
prev_stable = None

while True:
    t0 = time.perf_counter()

    if IS_FILE:
        frame = still.copy()
        ok = True
    else:
        ok, frame = cap.read()
    if not ok:
        break

    results = model.predict(source=frame, imgsz=640, conf=0.05,         #--改成0.05进行测试，原0.25
                            classes=[TL_CLASS], verbose=False)
    annotated = frame.copy()

    # picks: 每个检出的红绿灯 = (颜色, 证据强度=最多票数, 置信度, 框, 裁剪图)
    picks = []
    for box in results[0].boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(frame.shape[1], x2), min(frame.shape[0], y2)
        crop = frame[y1:y2, x1:x2]
        if crop.size == 0:
            continue

        color, votes = traffic_light_color(crop)
        strength = max(votes.values()) if votes else 0
        picks.append((color, strength, float(box.conf), (x1, y1, x2, y2), crop))

        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 255), 2)
        cv2.putText(annotated, f"{color} v={strength}", (x1, max(18, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

    # ---- 谁票数最多就信谁，不让弱证据劫持 ----
    best_crop = None
    if picks:
        color, strength, conf, b, crop = max(picks, key=lambda p: p[1])
        best_crop = crop
        raw = {"red": "STOP", "yellow": "SLOW", "green": "GO"}.get(color, "UNKNOWN")
    else:
        raw = "NO LIGHT"

    stable = stab.push(raw)
    if stable != prev_stable:
        prev_stable = stable
        print(f"[稳定决策] {stable}   (原始={raw}, 框数={len(picks)})")

    # ---- 画面 ----
    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 74), (0, 0, 0), -1)
    cv2.putText(annotated, stable, (10, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 1.15, DEC_COLOR[stable], 3)
    cv2.putText(annotated, f"raw: {raw}  boxes: {len(picks)}", (10, 66),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1)

    dt = time.perf_counter() - t0
    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt
    cv2.putText(annotated, f"{fps:4.1f} FPS", (annotated.shape[1] - 130, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    cv2.imshow("SmartCar-AEB stable", annotated)

    crop_view = np.zeros((200, 200, 3), np.uint8)
    if best_crop is not None:
        crop_view = cv2.resize(best_crop, (200, 200))
    cv2.imshow("TL crop", crop_view)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

if not IS_FILE:
    cap.release()
cv2.destroyAllWindows()
print("已退出")
