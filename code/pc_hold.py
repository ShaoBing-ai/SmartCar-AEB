# -*- coding: utf-8 -*-
"""
持续发一个动作 + 同时把 Nano 打回来的日志显示出来。

用法（在 PyCharm 的 Terminal 里跑）：

    python pc_hold.py GO 10       连续发 GO，持续 10 秒
    python pc_hold.py SLOW 5      连续发 SLOW，持续 5 秒
    python pc_hold.py BRAKE 3

为什么要这个脚本：
    Nano 上有 800ms 看门狗，手动在串口监视器里发一条 GO，
    0.8 秒后车就自己停了 —— PID 根本来不及收敛（要 3~5 秒）。

为什么还要"边发边读"：
    串口同一时间只能被一个程序打开。这个脚本占着串口，
    Arduino IDE 的监视器就打不开了 —— 那就看不到 Nano 的日志。
    所以这里开一个线程，一边发命令，一边把 Nano 回传的每一行打出来。
"""

import sys
import threading
import time

import serial_link

if len(sys.argv) > 1:
    cmd = sys.argv[1].upper()
else:
    cmd = "GO"
if len(sys.argv) > 2:
    sec = float(sys.argv[2])
else:
    sec = 10.0

link = serial_link.UartLink(enabled=True)
if link.ser is None:
    print("串口没打开，退出")
    raise SystemExit(1)

stop_flag = threading.Event()


def reader():
    """后台线程：把 Nano 打回来的每一行显示出来。"""
    while not stop_flag.is_set():
        try:
            line = link.ser.readline()
        except Exception:
            break
        if line:
            text = line.decode("utf-8", "replace").rstrip()
            if text:
                print("NANO> " + text)
        else:
            time.sleep(0.005)


t = threading.Thread(target=reader, daemon=True)
t.start()

print("连续发 %s，持续 %.1f 秒（每 0.2 秒一条）" % (cmd, sec))
print("按 Ctrl+C 可提前结束")
t0 = time.time()
try:
    while time.time() - t0 < sec:
        link.send(cmd)
        time.sleep(0.2)
except KeyboardInterrupt:
    print("\n手动中断")
finally:
    link.send("STOP")
    time.sleep(0.4)
    stop_flag.set()
    time.sleep(0.2)
    link.close()
    print(link.summary())
