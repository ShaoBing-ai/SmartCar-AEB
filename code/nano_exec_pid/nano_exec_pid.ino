/*
 * 执行层 v2：串口动作 → 速度闭环 → 四个电机
 *
 * 和 nano_exec 的区别：
 *   nano_exec     = 开环，给固定 PWM（GO→150，SLOW→100）
 *   nano_exec_pid = 闭环，给目标转速（rpm），由 PID 自己算 PWM
 *
 * 为什么要闭环：
 *   电池电压从 12.6V 掉到 9.6V，同样的 PWM 转速会从 150 掉到 120。
 *   开环的"GO"越跑越慢，闭环的"GO"一直守着 150 rpm。
 *
 * 接线（在上一步基础上只加一根）：
 *   左前编码器 A → D2   （已接）
 *   右前编码器 A → D3   （新接；左前的 B 线从 D3 拔掉）
 *   左前编码器 VCC → Nano 5V（5V 分线），GND → GND
 *   右前编码器 VCC → Nano 5V（5V 分线），GND → GND
 *   其余电机/驱动接线不变
 *
 * 为什么放弃 B 相：
 *   之前实测过，B 相判向不可靠（net/edges 一直 -1）。
 *   速度闭环只需要"转多快"，方向由控制指令知道——所以只留 A 相。
 */

// ---- 左板 ----
const int L1_IN1 = 7,  L1_IN2 = 8,  L1_PWM = 9;    // 左前
const int L2_IN1 = 11, L2_IN2 = 12, L2_PWM = 10;   // 左后

// ---- 右板 ----
const int R1_IN1 = A0, R1_IN2 = A1, R1_PWM = 5;    // 右前
const int R2_IN1 = A2, R2_IN2 = A3, R2_PWM = 6;    // 右后

const int STBY = 4;
const int ENC_L = 2;    // 左前编码器 A 相
const int ENC_R = 3;    // 右前编码器 A 相

const bool INV_L1 = false, INV_L2 = false;
const bool INV_R1 = true,  INV_R2 = true;

// ---- 编码器 ----
volatile long edgesL = 0;
volatile long edgesR = 0;
void isrL() { edgesL++; }
void isrR() { edgesR++; }
const float PULSES_PER_REV = 624.0;

// ---- 控制周期与 PID 参数 ----
const unsigned long DT_MS = 50;
const float DT = DT_MS / 1000.0;
const float KP = 3.0;
const float KI = 2.5;
const float INTEG_MAX = 120.0;

float integL = 0, integR = 0;
bool satL = false, satR = false;

// ---- 目标转速 ----
const float RPM_GO   = 150.0;
const float RPM_SLOW = 80.0;

// ---- 看门狗 ----
const unsigned long TIMEOUT_MS = 800;
unsigned long lastCmdMs = 0;
bool timedOut = false;

// 0=GO 1=SLOW 2=BRAKE 3=STOP 4=HOLD
int mode = 3;
unsigned long lastT = 0;

void setMotor(int in1, int in2, int pwm, int spd) {
  if (spd > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwm, spd);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwm, 0);
  }
}

// 带镜像翻转的版本
void setMotorInv(int in1, int in2, int pwm, int spd, bool inv) {
  if (spd > 0) {
    digitalWrite(in1, inv ? LOW : HIGH);
    digitalWrite(in2, inv ? HIGH : LOW);
    analogWrite(pwm, spd);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwm, 0);
  }
}

void brakeMotor(int in1, int in2, int pwm) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
  analogWrite(pwm, 255);
}

// 清掉停着的时候积攒的脉冲，否则一发 GO 会算出一个离谱的高速
void clearEdges() {
  noInterrupts();
  edgesL = 0;
  edgesR = 0;
  interrupts();
}

void driveSide(int spd, bool left) {
  int pwmOut = spd;
  if (pwmOut > 255) pwmOut = 255;
  if (pwmOut < 0)   pwmOut = 0;
  if (left) {
    setMotorInv(L1_IN1, L1_IN2, L1_PWM, pwmOut, INV_L1);
    setMotorInv(L2_IN1, L2_IN2, L2_PWM, pwmOut, INV_L2);
  } else {
    setMotorInv(R1_IN1, R1_IN2, R1_PWM, pwmOut, INV_R1);
    setMotorInv(R2_IN1, R2_IN2, R2_PWM, pwmOut, INV_R2);
  }
}

void stopAll() {
  setMotor(L1_IN1, L1_IN2, L1_PWM, 0);
  setMotor(L2_IN1, L2_IN2, L2_PWM, 0);
  setMotor(R1_IN1, R1_IN2, R1_PWM, 0);
  setMotor(R2_IN1, R2_IN2, R2_PWM, 0);
  integL = 0; integR = 0; satL = false; satR = false;
}

void brakeAll() {
  brakeMotor(L1_IN1, L1_IN2, L1_PWM);
  brakeMotor(L2_IN1, L2_IN2, L2_PWM);
  brakeMotor(R1_IN1, R1_IN2, R1_PWM);
  brakeMotor(R2_IN1, R2_IN2, R2_PWM);
  integL = 0; integR = 0; satL = false; satR = false;
}

// 单个 PID 一步，返回 PWM
int pidStep(float target, float actual, float &integ, bool &sat) {
  float err = target - actual;

  if (!sat) {
    integ += err * DT;
    if (integ >  INTEG_MAX) integ =  INTEG_MAX;
    if (integ < -INTEG_MAX) integ = -INTEG_MAX;
  }

  float u = KP * err + KI * integ;
  sat = (u >= 255.0) || (u <= 0.0);

  int pwm = (int)u;
  if (pwm > 255) pwm = 255;
  if (pwm < 0)   pwm = 0;
  return pwm;
}

void setup() {
  pinMode(L1_IN1, OUTPUT); pinMode(L1_IN2, OUTPUT); pinMode(L1_PWM, OUTPUT);
  pinMode(L2_IN1, OUTPUT); pinMode(L2_IN2, OUTPUT); pinMode(L2_PWM, OUTPUT);
  pinMode(R1_IN1, OUTPUT); pinMode(R1_IN2, OUTPUT); pinMode(R1_PWM, OUTPUT);
  pinMode(R2_IN1, OUTPUT); pinMode(R2_IN2, OUTPUT); pinMode(R2_PWM, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(ENC_L, INPUT);
  pinMode(ENC_R, INPUT);

  digitalWrite(STBY, HIGH);
  stopAll();

  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);
  clearEdges();

  Serial.begin(115200);
  lastCmdMs = millis();
  Serial.println("=== 执行层 v2（速度闭环）===");
}

void loop() {
  // ---------- 收指令 ----------
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.length() > 0) {
      int oldMode = mode;
      if (cmd == "GO")          { mode = 0; Serial.println("+GO"); }
      else if (cmd == "SLOW")   { mode = 1; Serial.println("+SLOW"); }
      else if (cmd == "BRAKE")  { mode = 2; Serial.println("+BRAKE"); }
      else if (cmd == "STOP")   { mode = 3; Serial.println("+STOP"); }
      else if (cmd == "HOLD")   { mode = 4; Serial.println("+HOLD"); }
      else                      { Serial.print("-"); Serial.println(cmd); }

      lastCmdMs = millis();
      timedOut = false;
      // 只在"动作真的变了"时才清计数。
      // 电脑每 0.2 秒发一次心跳，如果每次心跳都清，
      // 就会把正在测量的那 50ms 里的脉冲砍掉 —— 转速读数会偏低三成（实测过）。
      if (mode != oldMode) clearEdges();

      if (mode == 2)      brakeAll();
      else if (mode >= 3) stopAll();
    }
  }

  // ---------- 看门狗 ----------
  if (!timedOut && (millis() - lastCmdMs) > TIMEOUT_MS) {
    timedOut = true;
    mode = 3;
    stopAll();
    clearEdges();
    Serial.println("[超时] 超过 800ms 没收到命令，自动停车");
  }

  // ---------- 闭环 ----------
  if (mode == 0 || mode == 1) {
    unsigned long now = millis();
    if (now - lastT >= DT_MS) {
      lastT = now;

      float target = (mode == 0) ? RPM_GO : RPM_SLOW;

      long eL, eR;
      noInterrupts();
      eL = edgesL; edgesL = 0;
      eR = edgesR; edgesR = 0;
      interrupts();

      float rpmL = ((float)eL / PULSES_PER_REV) / DT * 60.0;
      float rpmR = ((float)eR / PULSES_PER_REV) / DT * 60.0;

      int pwmL = pidStep(target, rpmL, integL, satL);
      int pwmR = pidStep(target, rpmR, integR, satR);

      driveSide(pwmL, true);
      driveSide(pwmR, false);

      static unsigned long lastPrint = 0;
      if (now - lastPrint >= 250) {
        lastPrint = now;
        Serial.print("tgt:"); Serial.print(target, 0);
        Serial.print(" L:"); Serial.print(rpmL, 0);
        Serial.print(" R:"); Serial.print(rpmR, 0);
        Serial.print(" pwmL:"); Serial.print(pwmL);
        Serial.print(" pwmR:"); Serial.println(pwmR);
      }
    }
  }
}
