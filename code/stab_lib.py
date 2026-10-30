class Stabilizer:
    """把抖来抖去的原始决策，变成稳定的决策。

    三条规则：
      1) 危险信号走快车道：连续 SAFE_FRAMES 帧 STOP 就直接生效，不等投票
      2) 普通信号走滑窗投票：最近 WINDOW 帧里至少 NEED 帧一致
      3) 迟滞：挑战者必须严格多于现役的票数才能上位，平票保持现状
    """

    def __init__(self, window=10, need=6, safe_frames=2):
        self.window = window
        self.need = need
        self.safe_frames = safe_frames
        self.hist = []
        self.stable = "NO LIGHT"
        self.danger_run = 0

    def push(self, raw):
        # ---- 快车道 ----
        if raw == "STOP":
            self.danger_run += 1
        else:
            self.danger_run = 0

        if self.danger_run >= self.safe_frames:
            if self.stable != "STOP":
                self.stable = "STOP"
                self.hist.clear()
            return self.stable

        # ---- 慢车道 ----
        self.hist.append(raw)
        if len(self.hist) > self.window:
            self.hist.pop(0)

        if len(self.hist) < self.window:
            return self.stable

        counts = {}
        for d in self.hist:
            counts[d] = counts.get(d, 0) + 1
        best, n = max(counts.items(), key=lambda kv: kv[1])

        if n < self.need:
            return self.stable
        if counts.get(self.stable, 0) >= n:
            return self.stable        # 挑战者没赢过卫冕者，不换
        self.stable = best
        return self.stable