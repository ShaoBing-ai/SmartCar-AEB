import time
from pathlib import Path

import cv2

from tl_lib import find_light_blobs, build_bright_mask, COLOR_BGR

SOURCE = 0
IS_FILE = isinstance(SOURCE, str)

DEC_COLOR = {
    "STOP": (0, 0, 255),
    "SLOW": (0, 255, 255),
    "GO":   (0, 255, 0),
    "NO LIGHT": (160, 160, 160),
}

cap = cv2.VideoCapture(SOURCE)
if not IS_FILE and not cap.isOpened():
    raise SystemExit("摄像头打不开")

still = None
if IS_FILE:
    still = cv2.imread(SOURCE)
    if still is None:
        raise SystemExit(f"图片读不进来：{SOURCE}")

fps = 0.0
prev = None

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
    annotated = frame.copy()

    for b in blobs[:5]:
        x1, y1, x2, y2 = b["box"]
        c = COLOR_BGR[b["color"]]
        cv2.rectangle(annotated, (x1, y1), (x2, y2), c, 2)
        cv2.putText(annotated,
                    f'{b["color"]} A={b["area"]} f={b["fill"]}',
                    (x1, max(16, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2)

    if blobs:
        b = blobs[0]
        raw = {"red": "STOP", "yellow": "SLOW", "green": "GO"}[b["color"]]
        detail = f'{b["color"]}  A={b["area"]}  f={b["fill"]}  c={b["circ"]}'
    else:
        raw = "NO LIGHT"
        detail = ""

    if raw != prev:
        prev = raw
        print(f"[原始] {raw}   {detail}   共 {len(blobs)} 块")

    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 74), (0, 0, 0), -1)
    cv2.putText(annotated, raw, (10, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 1.15, DEC_COLOR[raw], 3)
    cv2.putText(annotated, detail, (10, 66),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1)

    dt = time.perf_counter() - t0
    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt
    cv2.putText(annotated, f"{fps:4.1f} FPS", (annotated.shape[1] - 130, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    cv2.imshow("SmartCar-AEB cv-detect", annotated)
    cv2.imshow("bright mask", build_bright_mask(frame))

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

if not IS_FILE:
    cap.release()
cv2.destroyAllWindows()
print("已退出")