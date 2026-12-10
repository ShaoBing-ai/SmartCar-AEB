"""
电脑端串口发送测试（配合 nano_serial_recv.ino）

作用：从电脑往 Nano 发五种动作 + 一个乱码，
     看 Nano 有没有回话，灯有没有跟着变。

跑之前：
  1. Nano 插上 USB
  2. 关掉 Arduino IDE 的串口监视器（它开着会占住端口）
  3. 直接运行本文件
"""

import sys
import time

import serial
from serial.tools import list_ports

BAUD = 115200

# 依次要发的：5 个合法动作 + 1 个故意瞎编的
ACTIONS = ["GO", "SLOW", "BRAKE", "STOP", "HOLD", "HELLO"]


def find_nano_port():
    """在串口列表里找 CH340（Nano 用的 USB 转串口芯片）。"""
    for p in list_ports.comports():
        text = f"{p.description or ''} {p.hwid or ''}".upper()
        if "CH340" in text or "USB-SERIAL" in text:
            return p.device, p.description
    return None, None


def main():
    port, desc = find_nano_port()

    if port is None:
        print("❌ 没找到 Nano 的串口（CH340）。")
        print("   请检查：USB 线插好了吗？设备管理器里有没有 COM 口？")
        print("\n当前系统里的所有串口：")
        for p in list_ports.comports():
            print(f"   {p.device}  |  {p.description}")
        print("\n如果这里一个 CH340 都没有，说明 Nano 没连上。")
        sys.exit(1)

    print(f"✅ 找到串口 {port}  ({desc})")
    print(f"   波特率 {BAUD}，等 Nano 重启…")

    # 打开串口会触发 Arduino 复位，等它启动完
    ser = serial.Serial(port, BAUD, timeout=1.5)
    time.sleep(2.0)
    ser.reset_input_buffer()

    ok, bad = 0, 0
    print("\n" + "=" * 46)
    for act in ACTIONS:
        ser.write((act + "\n").encode("ascii"))
        time.sleep(0.4)

        reply = ser.readline().decode(errors="replace").strip()
        if reply.startswith("+"):
            ok += 1
            mark = "✅"
        else:
            bad += 1
            mark = "❌"

        shown = reply if reply else "(没有回复)"
        print(f"{mark}  发送 {act:<6} → Nano 回：{shown}")
        time.sleep(0.6)

    ser.close()

    print("=" * 46)
    print(f"通过 {ok} 个，失败 {bad} 个")

    if ok == 5 and bad == 1:
        print("\n🎉 串口打通了！5 个动作全收到，瞎编的那个也被正确拒绝。")
        print("   顺便看一眼板子上的 L 灯，它应该按动作在闪。")
    elif ok == 5 and bad == 0:
        print("\n⚠️ 5 个动作都收到了，但瞎编的那个也回了 '+'？")
        print("   把 nano_serial_recv.ino 重新上传一遍。")
    elif ok == 0:
        print("\n⚠️ 一个都没收到。三个可能：")
        print("   1. Arduino 的串口监视器还开着，占住了端口")
        print("   2. 上传的程序不是 nano_serial_recv")
        print("   3. 波特率不是 115200")
    else:
        print("\n⚠️ 部分通了，把上面的输出发我看看。")


if __name__ == "__main__":
    main()
