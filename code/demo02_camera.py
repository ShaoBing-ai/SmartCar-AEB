import time
from pathlib import Path
import cv2
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parent.parent
model = YOLO(str(ROOT / "code" / "yolov8n.pt"))

# 只关心这 6 类，别的（杯子、椅子、键盘……）不报
WANTED = {
    0: "person",
    2: "car",
    5: "bus",
    7: "truck",
    9: "traffic light",
    11: "stop sign",
}

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

if not cap.isOpened():
    raise SystemExit("摄像头打不开：检查是否被别的软件占用")

fps = 0.0
while True:
    t0 = time.perf_counter()
    ok, frame = cap.read()
    if not ok:
        break

    results = model.predict(
        source=frame,
        imgsz=640,                    # 改 416 更快，改 640 更准
        conf=0.4,                     # 低于 0.4 的框不报
        classes=list(WANTED.keys()),   # 只要这 6 类
        verbose=False,
    )
    r = results[0]

    annotated = r.plot()               # 把框画到画面上

    # 数一数画面里各有多少个
    counts = {}
    for box in r.boxes:
        name = model.names[int(box.cls)]
        counts[name] = counts.get(name, 0) + 1

    dt = time.perf_counter() - t0
    fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt
    cv2.putText(annotated, f"FPS {fps:5.1f}", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    y = 65
    for name, n in counts.items():
        cv2.putText(annotated, f"{name}: {n}", (10, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        y += 28

    cv2.imshow("SmartCar-AEB demo02", annotated)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
print("已退出")