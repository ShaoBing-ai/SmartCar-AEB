import time

import cv2

from tl_lib import find_light_blobs, build_bright_mask, COLOR_BGR
from stab_lib import Stabilizer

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

stab = Stabilizer()
fps = 0.0
prev_stable = None
raw_switch = 0          # 原始结果一帧一换的次数，用来量化抖动
prev_raw = None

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
        cv2.putText(annotated, f'{b["color"]} A={b["area"]} f={b["fill"]}',
                    (x1, max(16, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2)

    if blobs:
        b = blobs[0]
        raw = TO_DEC[b["color"]]
        detail = f'{b["color"]} A={b["area"]} f={b["fill"]} c={b["circ"]}'
    else:
        raw = "NO LIGHT"
        detail = ""

    if raw != prev_raw:
        raw_switch += 1
        prev_raw = raw

    stable = stab.push(raw)
    if stable != prev_stable:
        prev_stable = stable
        print(f"[稳定] {stable}   (原始={raw}, 共{len(blobs)}块)")

    cv2.rectangle(annotated, (0, 0), (annotated.shape[1], 74), (0, 0, 0), -1)
    cv2.putText(annotated, stable, (10, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 1.15, DEC_COLOR[stable], 3)
    cv2.putText(annotated, f"raw: {raw}  switch: {raw_switch}", (10, 66),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1)

    dt = time.perf_counter() - t0
    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt
    cv2.putText(annotated, f"{fps:4.1f} FPS", (annotated.shape[1] - 130, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    cv2.imshow("SmartCar-AEB v2", annotated)
    cv2.imshow("bright mask", build_bright_mask(frame))

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

if not IS_FILE:
    cap.release()
cv2.destroyAllWindows()
print(f"退出。原始结果共跳变 {raw_switch} 次")