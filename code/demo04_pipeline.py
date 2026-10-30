import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

from color_lib import traffic_light_color

ROOT = Path(__file__).resolve().parent.parent
model = YOLO(str(ROOT / "code" / "yolov8n.pt"))

TL_CLASS = 9        # COCO 里"红绿灯"的编号是 9
SOURCE = 0          # 0 = 摄像头；改成一张图片的路径 = 离线回放
IS_FILE = isinstance(SOURCE, str)

cap = cv2.VideoCapture(SOURCE)
if not IS_FILE and not cap.isOpened():
    raise SystemExit("摄像头打不开：检查是否被占用")

still = None
if IS_FILE:
    still = cv2.imread(SOURCE)
    if still is None:
        raise SystemExit(f"图片读不进来：{SOURCE}")

fps = 0.0
prev_decision = None

while True:
    t0 = time.perf_counter()

    if IS_FILE:
        frame = still.copy()
        ok = True
    else:
        ok, frame = cap.read()
    if not ok:
        break

    # 只找红绿灯这一类，其他全不管
    results = model.predict(source=frame, imgsz=640, conf=0.25,
                            classes=[TL_CLASS], verbose=False)
    r = results[0]
    annotated = frame.copy()

    last_crop = None
    tl_colors = []

    for box in r.boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(frame.shape[1], x2), min(frame.shape[0], y2)
        crop = frame[y1:y2, x1:x2]
        if crop.size == 0:
            continue

        color, votes = traffic_light_color(crop)
        tl_colors.append(color)
        last_crop = crop.copy()

        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 255), 2)
        cv2.putText(annotated, f"{color} c={float(box.conf):.2f}",
                    (x1, max(18, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

    # ---- 决策：宁可停，不可冲 ----
    if "red" in tl_colors:
        decision, dcolor = "STOP", (0, 0, 255)
    elif "yellow" in tl_colors:
        decision, dcolor = "SLOW", (0, 255, 255)
    elif "green" in tl_colors:
        decision, dcolor = "GO", (0, 255, 0)
    elif tl_colors:
        decision, dcolor = "UNKNOWN", (160, 160, 160)
    else:
        decision, dcolor = "NO LIGHT", (160, 160, 160)

    if decision != prev_decision:
        prev_decision = decision
        print(f"[决策变化] {decision}   检测到 {len(tl_colors)} 个红绿灯 {tl_colors}")

    # 顶部黑条 + 大字
    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 46), (0, 0, 0), -1)
    cv2.putText(annotated, decision, (10, 34),
                cv2.FONT_HERSHEY_SIMPLEX, 1.1, dcolor, 3)

    dt = time.perf_counter() - t0
    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt
    cv2.putText(annotated, f"{fps:4.1f} FPS",
                (annotated.shape[1] - 130, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    cv2.imshow("SmartCar-AEB pipeline", annotated)

    # 第二个窗口：把算法"看到"的那块小图放大，方便调参
    crop_view = np.zeros((200, 200, 3), np.uint8)
    if last_crop is not None:
        crop_view = cv2.resize(last_crop, (200, 200))
    cv2.imshow("TL crop", crop_view)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

if not IS_FILE:
    cap.release()
cv2.destroyAllWindows()
print("已退出")