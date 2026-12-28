/* 执行层：串口收到动作 → 驱动四个电机
 *
 * 接线（和 nano_motor_both 完全一致，不用重接）：
 *   1号板（左）： AIN1→D7  AIN2→D8  PWMA→D9   ← 左前
 *                BIN1→D11 BIN2→D12 PWMB→D10  ← 左后
 *   2号板（右）： AIN1→A0  AIN2→A1  PWMA→D5   ← 右前
 *                BIN1→A2  BIN2→A3  PWMB→D6   ← 右后
 *   两块板 STBY 都接 D4，VCC 都接 5V，VM 都接 6V
 *
 * 电脑发来的动作（每行一个，\n 结尾）：
 *   GO     → 前进，PWM=150
 *   SLOW   → 慢速前进，PWM=100
 *   BRAKE  → 短接刹车（电机制动，车立刻停下）
 *   STOP   → 断电滑行
 *   HOLD   → 同 STOP（保持不动）
 *   其他   → 回 "-未知"，动作不变
 *
 * 安全设计：**800ms 没收到命令就自动停车**。
 *   串口线被扯断、电脑卡死、代码崩了 —— 车都不会一直跑。
 *   这是失效安全（fail-safe）的第一层。
 */

const int STBY = 4;

// ---- 左板 ----
const int L1_IN1 = 7,  L1_IN2 = 8,  L1_PWM = 9;    // 左前
const int L2_IN1 = 11, L2_IN2 = 12, L2_PWM = 10;   // 左后

// ---- 右板 ----
const int R1_IN1 = A0, R1_IN2 = A1, R1_PWM = 5;    // 右前
const int R2_IN1 = A2, R2_IN2 = A3, R2_PWM = 6;    // 右后

// 左右镜像安装，右侧两个已翻转过（和 nano_motor_both 一致）
const bool INV_L1 = false;
const bool INV_L2 = false;
const bool INV_R1 = true;
const bool INV_R2 = true;

const int SPEED_GO   = 150;
const int SPEED_SLOW = 100;

const unsigned long TIMEOUT_MS = 800;   // 多久没收到命令就自动停
const int LED = LED_BUILTIN;

// 0=GO 1=SLOW 2=BRAKE 3=STOP 4=HOLD
int mode = 3;
unsigned long lastCmdMs = 0;
bool timedOut = false;

void setMotor(int in1, int in2, int pwm, int spd, bool inv) {
  if (spd > 0) {
    digitalWrite(in1, inv ? LOW : HIGH);
    digitalWrite(in2, inv ? HIGH : LOW);
    analogWrite(pwm, spd);
  } else if (spd < 0) {
    digitalWrite(in1, inv ? HIGH : LOW);
    digitalWrite(in2, inv ? LOW : HIGH);
    analogWrite(pwm, -spd);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwm, 0);
  }
}

// 短接刹车：两个方向脚都拉高，电机两端被短接，转动受阻
void brakeMotor(int in1, int in2, int pwm) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
  analogWrite(pwm, 255);
}

void drive(int spd) {
  setMotor(L1_IN1, L1_IN2, L1_PWM, spd, INV_L1);
  setMotor(L2_IN1, L2_IN2, L2_PWM, spd, INV_L2);
  setMotor(R1_IN1, R1_IN2, R1_PWM, spd, INV_R1);
  setMotor(R2_IN1, R2_IN2, R2_PWM, spd, INV_R2);
}

void stopAll() {
  drive(0);
}

void brakeAll() {
  brakeMotor(L1_IN1, L1_IN2, L1_PWM);
  brakeMotor(L2_IN1, L2_IN2, L2_PWM);
  brakeMotor(R1_IN1, R1_IN2, R1_PWM);
  brakeMotor(R2_IN1, R2_IN2, R2_PWM);
}

void applyMode() {
  if (mode == 0)        drive(SPEED_GO);
  else if (mode == 1)   drive(SPEED_SLOW);
  else if (mode == 2)   brakeAll();
  else                  stopAll();       // STOP / HOLD
}

void setup() {
  pinMode(L1_IN1, OUTPUT); pinMode(L1_IN2, OUTPUT); pinMode(L1_PWM, OUTPUT);
  pinMode(L2_IN1, OUTPUT); pinMode(L2_IN2, OUTPUT); pinMode(L2_PWM, OUTPUT);
  pinMode(R1_IN1, OUTPUT); pinMode(R1_IN2, OUTPUT); pinMode(R1_PWM, OUTPUT);
  pinMode(R2_IN1, OUTPUT); pinMode(R2_IN2, OUTPUT); pinMode(R2_PWM, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(LED, OUTPUT);

  digitalWrite(STBY, HIGH);
  stopAll();                 // 上电先停住
  Serial.begin(115200);
  lastCmdMs = millis();
  Serial.println("=== 执行层就绪 ===");
}

void loop() {
  // ---------- 收指令 ----------
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.length() > 0) {
      if (cmd == "GO")          { mode = 0; Serial.println("+GO"); }
      else if (cmd == "SLOW")   { mode = 1; Serial.println("+SLOW"); }
      else if (cmd == "BRAKE")  { mode = 2; Serial.println("+BRAKE"); }
      else if (cmd == "STOP")   { mode = 3; Serial.println("+STOP"); }
      else if (cmd == "HOLD")   { mode = 4; Serial.println("+HOLD"); }
      else                      { Serial.print("-"); Serial.println(cmd); }

      lastCmdMs = millis();
      timedOut = false;
      applyMode();
      digitalWrite(LED, mode == 0 ? HIGH : LOW);
    }
  }

  // ---------- 看门狗：太久没命令就停车 ----------
  if (!timedOut && (millis() - lastCmdMs) > TIMEOUT_MS) {
    timedOut = true;
    mode = 3;
    stopAll();
    digitalWrite(LED, LOW);
    Serial.println("[超时] 超过 800ms 没收到命令，自动停车");
  }
}
