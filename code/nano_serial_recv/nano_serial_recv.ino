/*
 * 串口接收测试（第 1 步：只验证"电脑发的话，Nano 能听见"）
 *
 * 这一版【不驱动电机】，只做两件事：
 *   1. 收到电脑发来的一行文字，原样回一句 "+动作名"
 *   2. 用板载的 L 灯（D13）把动作显示出来
 *
 * 五个动作和对应的灯：
 *   GO     → 灯常亮
 *   SLOW   → 慢闪（0.5 秒一次）
 *   BRAKE  → 快闪（0.1 秒一次）
 *   STOP   → 灯常灭
 *   HOLD   → 慢闪（1 秒一次）
 *   其他   → 回 "-未知"，灯不变
 *
 * 串口设置：115200，换行符选 "换行符(\\n)" 或 "NL 和 CR"
 */

const int LED = LED_BUILTIN;   // 板载 L 灯，D13

// 0=GO 1=SLOW 2=BRAKE 3=STOP 4=HOLD
int mode = 3;
unsigned long lastBlink = 0;
bool ledState = false;

void setup() {
  Serial.begin(115200);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);
}

void loop() {
  // ---------- 收指令 ----------
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.length() > 0) {
      if (cmd == "GO") {
        mode = 0;  Serial.println("+GO");
      } else if (cmd == "SLOW") {
        mode = 1;  Serial.println("+SLOW");
      } else if (cmd == "BRAKE") {
        mode = 2;  Serial.println("+BRAKE");
      } else if (cmd == "STOP") {
        mode = 3;  Serial.println("+STOP");
      } else if (cmd == "HOLD") {
        mode = 4;  Serial.println("+HOLD");
      } else {
        Serial.print("-"); Serial.println(cmd);
      }
    }
  }

  // ---------- 按模式点灯（不用 delay，不卡住） ----------
  unsigned long now = millis();

  if (mode == 0) {                 // GO：常亮
    digitalWrite(LED, HIGH);
  } else if (mode == 3) {          // STOP：常灭
    digitalWrite(LED, LOW);
  } else {
    unsigned long period;
    if (mode == 1)      period = 500;   // SLOW
    else if (mode == 2) period = 100;   // BRAKE
    else                period = 1000;  // HOLD

    if (now - lastBlink >= period) {
      lastBlink = now;
      ledState = !ledState;
      digitalWrite(LED, ledState ? HIGH : LOW);
    }
  }
}
