import time

import cv2

from tl_lib import find_light_blobs, build_bright_mask, COLOR_BGR
from stab_lib import Stabilizer
from track_lib import LightTracker

SOURCE = 0
IS_FILE = isinstance(SOURCE, str)

DEC_COLOR = {
    "STOP": (0, 0, 255),
    "SLOW": (0, 255, 255),
    "GO":   (0, 255, 0),
    "NO LIGHT": (160, 160, 160),
}
TO_DEC = {"red": "STOP", "yellow": "SLOW", "green": "GO"}

cap = cv2.VideoCapture(SOURCE)
if not IS_FILE and not cap.isOpened():
    raise SystemExit("摄像头打不开")

still = None
if IS_FILE:
    still = cv2.imread(SOURCE)
    if still is None:
        raise SystemExit(f"图片读不进来：{SOURCE}")

tracker = LightTracker(max_lost=15)
stab = Stabilizer()

fps = 0.0
prev_stable = None
prev_raw = None
raw_switch = 0
n_total = 0
n_hit = 0
n_coast = 0

while True:
    t0 = time.perf_counter()

    if IS_FILE:
        frame = still.copy()
        ok = True
    else:
        ok, frame = cap.read()
    if not ok:
        break

    blobs = find_light_blobs(frame)
    n_total += 1
    if blobs:
        n_hit += 1

    track = tracker.update(blobs)
    annotated = frame.copy()

    if track is None:
        raw = "NO LIGHT"
        detail = f"blobs={len(blobs)}"
    else:
        raw = TO_DEC[track["color"]]
        x1, y1, x2, y2 = track["box"]
        coasting = track["lost"] > 0
        if coasting:
            n_coast += 1
            box_color = (128, 128, 128)
            thick = 1
        else:
            box_color = COLOR_BGR[track["color"]]
            thick = 2
        cv2.rectangle(annotated, (x1, y1), (x2, y2), box_color, thick)
        tag = f'{track["color"]} lost={track["lost"]}'
        cv2.putText(annotated, tag, (x1, max(16, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 2)
        detail = f'{track["color"]} lost={track["lost"]} blobs={len(blobs)}'

    if raw != prev_raw:
        raw_switch += 1
        prev_raw = raw

    stable = stab.push(raw)
    if stable != prev_stable:
        prev_stable = stable
        print(f"[稳定] {stable}   (原始={raw}, {detail})")

    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 74), (0, 0, 0), -1)
    cv2.putText(annotated, stable, (10, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 1.15, DEC_COLOR[stable], 3)
    cv2.putText(annotated, f"raw: {raw}  switch: {raw_switch}", (10, 66),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1)

    hit = 100.0 * n_hit / n_total if n_total else 0.0
    cv2.putText(annotated, f"hit {hit:4.1f}%", (annotated.shape[1] - 200, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)
    cv2.putText(annotated, f"{fps:4.1f} FPS", (annotated.shape[1] - 120, 60),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    dt = time.perf_counter() - t0
    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt

    cv2.imshow("SmartCar-AEB v3", annotated)
    cv2.imshow("bright mask", build_bright_mask(frame))

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

if not IS_FILE:
    cap.release()
cv2.destroyAllWindows()

print("-" * 50)
print(f"总帧数 {n_total}")
print(f"检测命中 {n_hit} 帧，命中率 {100.0 * n_hit / n_total:.1f}%")
print(f"失帧沿用 {n_coast} 帧")
print(f"原始决策跳变 {raw_switch} 次")