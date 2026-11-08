# -*- coding: utf-8 -*-
"""
决策层：把三个感知模块的结论，仲裁成一个动作。

为什么需要单独一层？
    感知模块各自只会说"我看到 X"，它们不知道谁更重要。
    红灯和迎面走来的人同时出现，该听谁的？
    "谁说了算"的规则，就是决策层。

五个动作（注意：这和屏幕上显示的 SAFE/WARN/TOO CLOSE 不是一回事）：
    BRAKE  立刻刹停，最高优先级，**不受防抖影响**
    STOP   必须停（红灯）
    SLOW   减速（黄灯 / 斑马线 / TTC 预警）
    HOLD   目标刚刚消失，保持不动、不加速（失效安全）
    GO     正常行驶

两条设计原则（面试必问）：
    1. **制动优先级 > 舒适性优先级。**
       BRAKE 立即生效、不排队、不防抖；其余动作切换要连续 3 帧。
       因为"晚 3 帧刹车"会撞，"晚 3 帧加速"只是起步慢一点，
       代价完全不对称 —— 这就是安全系统的第一性原理。

    2. **看不见 ≠ 安全。**
       刚才还有目标、这一帧突然没了 → 判 HOLD，不是 GO。
       但从来没见过目标（空荡的路）→ 判 GO，
       否则车一步也走不了，成了"永远停在原地"。
       区别在于"有没有丢失历史"，不在于"现在看不看得见"。
"""

import time

ACTIONS = ("BRAKE", "STOP", "SLOW", "GO", "HOLD")


class Arbiter:
    """优先级仲裁器。每帧喂一次感知结果，吐出一个最终动作。"""

    def __init__(self, brake_ttc=1.5, warn_ttc=3.0, switch_need=3,
                 release_need=8, lost_hold_sec=1.5):
        self.brake_ttc = brake_ttc
        self.warn_ttc = warn_ttc
        self.switch_need = switch_need      # 非急刹动作，要连续几帧一致才切
        self.release_need = release_need    # 松开刹车要更多帧（迟滞）
        self.lost_hold_sec = lost_hold_sec  # 目标消失后保持多久

        self.action = "GO"
        self._pending = None
        self._count = 0
        self._last_seen = None
        self.changes = 0  # 动作切换次数（统计用，衡量稳定性）

    # ------------------------------------------------------------------
    # 内核：只看"这一帧"，算出理想动作和理由
    # ------------------------------------------------------------------
    def _raw(self, light, zebra, ttc, too_close, target_seen, now):
        # 优先级 1：刹停
        #   ★ 顺序不能反：主判据在前，兜底在后。
        #   TTC 能算出来就以 TTC 为准；贴脸只在 TTC 算不出来时才敢拍板。
        #   一开始把兜底写在前面，实测出现过 "TTC=8.92s 却因为贴脸急刹"，
        #   两个信号公开打架，将近一半的帧在乱刹车。
        if ttc is not None and ttc < self.brake_ttc:
            return "BRAKE", ["TTC %.2fs < %.1fs" % (ttc, self.brake_ttc)]
        if too_close and ttc is None:
            return "BRAKE", ["贴脸且 TTC 失效：框已占满画面"]

        # 优先级 2：红灯
        if light == "red":
            return "STOP", ["红灯"]

        # 优先级 3：减速（多个理由可以叠加，所以用 list 收集）
        why = []
        if light == "yellow":
            why.append("黄灯")
        if ttc is not None and ttc < self.warn_ttc:
            why.append("TTC %.2fs 预警" % ttc)
        if too_close:
            # 框已经占满画面，但 TTC 还能算出大数 —— 说明框高饱和、TTC 不可信。
            # 这种"两个信号打架"的局面不挑一个信，而是降到最保守又不说谎的动作。
            why.append("贴脸但 TTC 仍大（框高饱和）")
        if zebra:
            why.append("斑马线")
        if why:
            return "SLOW", why

        # 优先级 4：目标刚丢失 → 保持，不加速
        #   注意判据是 "现在没看见 且 刚才看见过"。
        #   如果现在正看着它（只是没有威胁），那是 GO，不是 HOLD。
        if (not target_seen) and self._last_seen is not None \
                and now - self._last_seen < self.lost_hold_sec:
            return "HOLD", ["目标刚消失 %.1fs" % (now - self._last_seen)]

        return "GO", ["无威胁"]

    # ------------------------------------------------------------------
    def update(self, light=None, zebra=False, ttc=None, too_close=False,
               target_seen=False, now=None):
        now = time.monotonic() if now is None else now

        if target_seen:
            self._last_seen = now

        raw, why = self._raw(light, zebra, ttc, too_close, target_seen, now)

        need = self.release_need if self.action == "BRAKE" else self.switch_need

        # ---- 急刹走快车道：不防抖，立刻生效 ----
        if raw == "BRAKE":
            if self.action != "BRAKE":
                self.action = "BRAKE"
                self.changes += 1
            self._pending, self._count = None, 0
            return {"action": self.action, "raw": raw, "why": why}

        # ---- 其余动作：连续 need 帧一致才切 ----
        if raw == self.action:
            self._pending, self._count = None, 0
        else:
            if raw == self._pending:
                self._count += 1
            else:
                self._pending, self._count = raw, 1
            if self._count >= need:
                self.action = raw
                self.changes += 1
                self._pending, self._count = None, 0

        return {"action": self.action, "raw": raw, "why": why}

    # 接串口时用这个：四个动作直接对应下位机指令
    def command(self):
        return "CMD " + self.action


# ----------------------------------------------------------------------
# 纯逻辑自测（不需要摄像头）
# ----------------------------------------------------------------------
if __name__ == "__main__":
    a = Arbiter()
    t = 0.0
    STEP = 0.2  # 模拟 5 FPS（比真机慢，方便看清防抖过程）

    def step(name, **kw):
        global t
        t += STEP
        r = a.update(now=t, **kw)
        print("%-26s → %-5s  (%s)" % (name, r["action"], " + ".join(r["why"])))

    step("空路", target_seen=False)
    step("空路", target_seen=False)
    step("空路", target_seen=False)

    print("--- 行人从远处走来 ---")
    for ttc in (8.0, 5.0, 3.4, 2.6, 2.2, 1.4):
        step("TTC=%.1fs" % ttc, ttc=ttc, target_seen=True)

    print("--- 行人停住不动（TTC 失效，但人还在视野里）---")
    for _ in range(10):
        step("看得见、没靠近", ttc=None, target_seen=True)

    print("--- 行人走出画面 ---")
    for i in range(6):
        step("消失 %.1fs" % ((i + 1) * STEP), ttc=None, target_seen=False)
    for i in range(4):
        step("消失 %.1fs" % ((7 + i) * STEP), ttc=None, target_seen=False)

    print("--- 红灯 ---")
    for _ in range(4):
        step("红灯", light="red", target_seen=False)
    print("--- 绿灯 ---")
    for _ in range(4):
        step("绿灯", light="green", target_seen=False)

    print("--- 贴脸，但 TTC 还能算出大数（两个信号打架）---")
    for _ in range(6):
        step("贴脸 TTC=9.0s", ttc=9.0, too_close=True, target_seen=True)

    print("--- 贴脸，且 TTC 彻底失效 ---")
    for _ in range(2):
        step("贴脸 TTC=--", ttc=None, too_close=True, target_seen=True)

    print()
    print("统计：动作共切换 %d 次" % a.changes)
