/*
 * 速度闭环 v2 —— P + I（比例 + 积分）
 *
 * v1 的结果（只有 P）：
 *   目标 150 → 实际 115（差 35）
 *   目标 200 → 实际 154（差 46）
 *   目标 100 → 实际  75（差 25）
 *   偏差稳定在目标值的 23% 左右，而且永远不变大也不变小。
 *
 * 为什么必然差这么多（可以自己推）：
 *   稳态时误差是常数 E，输出 PWM = Kp * E
 *   电机近似 rpm ≈ k * PWM，实测 k ≈ 1.1
 *   所以  目标 = rpm + E = 1.1*Kp*E + E = E*(1 + 1.1*Kp)
 *   Kp=3 时  E = 目标 / 4.3 ≈ 目标的 23%
 *   → 实测 23%，公式预测 23%，对上了。
 *
 * 积分在干什么：
 *   I 把"误差 × 时间"一点点攒起来，加到输出上。
 *   **只要还有误差，它就一直在涨；误差归零，它才停。**
 *   所以它能提供的正是 P 给不了的那份"维持转速所需的偏置"。
 *
 * 这一版新增两个必须有的保护，否则 I 会把事情搞砸：
 *   1. 积分限幅（integ 最多 ±300）——防止攒过头，冲上去下不来
 *   2. 条件积分（输出已经打满 0/255 时停止累积）——叫抗积分饱和
 *      没有它，启动那一下误差很大、输出打满，I 还在拼命攒，
 *      等转速追上来了，攒的那堆还得慢慢吐出来，车就冲过头了。
 *
 * 接线（不变）：
 *   PWMA->D9  AIN1->D7  AIN2->D8  STBY->D4
 *   VCC->5V   VM->降压6V   GND->GND   AO1/AO2->电机
 *   编码器 VCC->5V  GND->GND  A->D2
 *
 * 输出：target / actual / pwm / integ
 * 按 Ctrl + Shift + L 打开串口绘图器。
 */

// ---- 引脚 ----
const int PWMA = 9;
const int AIN1 = 7;
const int AIN2 = 8;
const int STBY = 4;
const int ENC_A = 2;

// ---- 编码器 ----
volatile long edges = 0;
void isrA() { edges++; }
const float PULSES_PER_REV = 624.0;

// ---- 控制周期 ----
const unsigned long DT_MS = 50;
const float DT = DT_MS / 1000.0;

// ---- 参数 ----
float Kp = 3.0;
float Ki = 0.8;      // ← 新加的
float Kd = 0.0;

float integ = 0.0;
float lastErr = 0.0;
bool  lastSaturated = false;
int   outPwm = 0;

const float INTEG_MAX = 300.0;

// ---- 测试流程 ----
float targets[] = { 150.0, 200.0, 100.0 };
const int N_TARGETS = 3;
const unsigned long HOLD_MS = 8000;
int  tIdx = -1;
unsigned long tStart = 0;
unsigned long lastT = 0;
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(ENC_A, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A), isrA, RISING);

  stopMotor();

  Serial.println("=== 速度闭环 v2（P + I）===");
  Serial.println("对比 v1：看 actual 是不是终于追上 target 了");
  delay(1000);
}

void loop() {
  unsigned long now = millis();

  if (tIdx < 0 || now - tStart >= HOLD_MS) {
    tIdx++;
    if (tIdx >= N_TARGETS) {
      stopMotor();
      integ = 0; lastErr = 0; outPwm = 0; lastSaturated = false;
      Serial.println("=== 一轮结束，8 秒后重来 ===");
      delay(8000);
      tIdx = -1;
      return;
    }
    tStart = now;
    lastErr = 0;                 // 注意：这一版**不清 integ**
    Serial.print("\n--- 新目标 ");
    Serial.print(targets[tIdx], 0);
    Serial.println(" rpm ---");
  }

  if (now - lastT < DT_MS) return;
  lastT = now;

  float target = targets[tIdx];

  long e;
  noInterrupts();
  e = edges;
  edges = 0;
  interrupts();

  float rpm = ((float)e / PULSES_PER_REV) / DT * 60.0;
  float err = target - rpm;

  // ---- 积分（带抗饱和）----
  if (!lastSaturated) {
    integ += err * DT;
    float lim = INTEG_MAX;
    if (integ >  lim) integ =  lim;
    if (integ < -lim) integ = -lim;
  }

  float deriv = (err - lastErr) / DT;
  lastErr = err;

  float u = Kp * err + Ki * integ + Kd * deriv;
  outPwm = (int)u;
  if (outPwm > 255) outPwm = 255;
  if (outPwm < 0)   outPwm = 0;

  lastSaturated = (u >= 255.0) || (u <= 0.0);

  if (outPwm > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, outPwm);
  } else {
    analogWrite(PWMA, 0);
  }

  if (now - lastPrint >= 200) {
    lastPrint = now;
    Serial.print("target:");
    Serial.print(target, 0);
    Serial.print(",actual:");
    Serial.print(rpm, 1);
    Serial.print(",pwm:");
    Serial.print(outPwm);
    Serial.print(",integ:");
    Serial.println(integ, 1);
  }
}

void stopMotor() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
