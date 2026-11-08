"""斑马线第 1 步：把画面里的亮条找出来，看清楚它们长什么样。

    SOURCE = 0                    → 摄像头实时
    SOURCE = "图片路径"            → 静态图片（方便反复调参、截图对比）

窗口说明：
    Zebra step1   原始画面 + ROI 分界线 + 检测到的条（绿框 + 长宽比/填充率）
    white mask    白色掩膜（黑底白条）—— 这个窗口才是你要盯的

按键：q 或 Esc 退出
"""

import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from zebra_lib import find_bars, split_roi

# ================= 只改这里 =================
SOURCE = 0            # 0 = 摄像头；图片示例：r"..\assets\zebra_test.jpg"
W, H = 640, 480
# ===========================================

IS_FILE = isinstance(SOURCE, str)


def draw_hud(frame, fps, n_bars, roi_top):
    """顶部黑条：条数 + FPS；并画出 ROI 分界线。"""
    bar = frame.copy()
    cv2.rectangle(bar, (0, 0), (frame.shape[1], 34), (0, 0, 0), -1)
    cv2.addWeighted(bar, 0.65, frame, 0.35, 0, frame)

    cv2.putText(frame, f"bars: {n_bars}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    cv2.putText(frame, f"{fps:4.1f} FPS", (frame.shape[1] - 130, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)

    cv2.line(frame, (0, roi_top), (frame.shape[1], roi_top), (0, 200, 255), 1)
    cv2.putText(frame, "ROI", (6, max(roi_top - 6, 12)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
    return frame


def main():
    cap = None
    static = None

    if IS_FILE:
        static = cv2.imread(SOURCE)
        if static is None:
            print(f"[错误] 读不到图片：{os.path.abspath(SOURCE)}")
            return
        print(f"[图片] {SOURCE}  {static.shape[1]}x{static.shape[0]}")
    else:
        cap = cv2.VideoCapture(SOURCE, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        if not cap.isOpened():
            print("[错误] 打不开摄像头，检查是不是被别的程序占用了")
            return

    fps = 0.0
    t_prev = time.time()

    while True:
        if IS_FILE:
            frame = static.copy()
        else:
            ok, frame = cap.read()
            if not ok:
                print("[错误] 读不到画面")
                break

        roi, roi_top = split_roi(frame)
        bars, mask = find_bars(roi)

        # 把检测结果画回原图（坐标要加回 roi_top）
        for b in bars:
            x1, y1, x2, y2 = b["box"]
            cv2.rectangle(frame, (x1, y1 + roi_top), (x2, y2 + roi_top),
                          (0, 255, 0), 2)
            cv2.putText(frame, f"{b['elong']:.1f}/{b['fill']:.2f}",
                        (x1, max(y1 + roi_top - 5, 40)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)

        now = time.time()
        dt = now - t_prev
        t_prev = now
        if dt > 0:
            fps = 0.9 * fps + 0.1 * (1.0 / dt)

        frame = draw_hud(frame, fps, len(bars), roi_top)

        cv2.imshow("Zebra step1", frame)
        cv2.imshow("white mask", mask)

        key = cv2.waitKey(0 if IS_FILE else 1) & 0xFF
        if key == ord("q") or key == 27:
            break
        if IS_FILE and key == -1:
            # 静态图：按任意键继续刷新画面，q 退出
            pass

    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
