"""
电脑 → Nano 的串口链路。

只做一件事：把动作名（GO/SLOW/BRAKE/STOP/HOLD）发过去，一行一个。

设计上的三个考虑：
1. 找不到板子就退化成"只打印"，不能让感知 demo 因为没插板子跑不起来
2. 打开串口会让 Nano 复位（DTR 拉低），所以打开后要等它启动完
3. 发送失败不能抛异常打断主循环，车还在跑，日志记一下就行
"""

import time

import serial
from serial.tools import list_ports

BAUD = 115200


def find_nano_port():
    """在串口列表里找 CH340（Nano 用的 USB 转串口芯片）。"""
    for p in list_ports.comports():
        text = ("%s %s" % (p.description or "", p.hwid or "")).upper()
        if "CH340" in text or "USB-SERIAL" in text:
            return p.device, p.description
    return None, None


class UartLink(object):
    """动作 → 串口。没插板子时所有 send() 都变成空操作。"""

    def __init__(self, baud=BAUD, enabled=True):
        self.ser = None
        self.sent = 0
        self.failed = 0

        if not enabled:
            print("[串口] 已关闭（USE_UART=False），只打印不发")
            return

        port, desc = find_nano_port()
        if port is None:
            print("[串口] 没找到 CH340，进入「只打印」模式")
            print("       当前串口：", [p.device for p in list_ports.comports()])
            return

        try:
            self.ser = serial.Serial(port, baud, timeout=0.2)
            time.sleep(1.8)          # 打开串口会触发 Arduino 复位，等它起来
            self.ser.reset_input_buffer()
            print("[串口] 已连接 %s  (%s)  波特率 %d" % (port, desc, baud))
        except Exception as e:
            print("[串口] 打开失败：%s" % e)
            print("[串口] 进入「只打印」模式")
            self.ser = None

    def send(self, action):
        """发一个动作。失败只记数，不抛异常。"""
        if self.ser is None:
            return False
        try:
            self.ser.write((action + "\n").encode("ascii"))
            self.sent += 1
            return True
        except Exception as e:
            self.failed += 1
            if self.failed <= 3:      # 只报前三次，别刷屏
                print("[串口] 发送失败：%s" % e)
            return False

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def summary(self):
        if self.ser is None and self.sent == 0:
            return "串口：未连接（只打印模式）"
        return "串口：发出 %d 条，失败 %d 条" % (self.sent, self.failed)
