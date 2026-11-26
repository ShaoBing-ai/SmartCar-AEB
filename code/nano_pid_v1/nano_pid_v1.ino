/*
 * 速度闭环 v1 —— 只用 P（比例）
 *
 * 目的：让轮子"稳稳地跑在目标转速上"，而不是你给多少 PWM 它就随缘跑多快。
 *
 * 为什么要闭环？
 *   开环（直接给 PWM）有三个甩不掉的毛病：
 *     1. 电池从 12.6V 掉到 9V，同一个 PWM 转速会一路往下掉
 *     2. 轮子压到地上、上坡、地面粗糙，转速立刻变
 *     3. 左右两个电机天生不一样，同样的 PWM 跑不一样快，车会跑偏
 *   闭环就是：**别管该给多少，先看现在多少，差了就补**。
 *
 * 这一版故意只放 P，让你亲眼看到它的死穴 —— 稳态误差。
 * 下一步加 I 才修得掉。
 *
 * 接线（不用改）：
 *   PWMA->D9  AIN1->D7  AIN2->D8  STBY->D4
 *   VCC->5V   VM->降压6V   GND->GND   AO1/AO2->电机
 *   编码器 VCC->5V  GND->GND  A->D2   （B 不用了，见下）
 *
 * 关于编码器 B：
 *   实测两种 A/B 接法都判不对方向，是这个采样方式的问题，不是接反。
 *   本项目只需要"跑多快"，方向由命令（AIN1/AIN2）决定，所以只用 A 相。
 *
 * 输出格式（给"串口绘图器"看的）：
 *   target:150.0,actual:141.2,pwm:118
 *   按 Ctrl + Shift + L 打开绘图器，能看到两条线。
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
// 必须固定！PID 的 I 和 D 都是"按时间"算的，周期乱跳，参数就永远调不稳。
const unsigned long DT_MS = 50;          // 50 ms = 每秒 20 次
const float DT = DT_MS / 1000.0;

// ---- 控制器参数 ----
float Kp = 3.0;    // 比例：差多少，补多少
float Ki = 0.0;    // 积分：暂时关掉（这一版就是要看它关掉的后果）
float Kd = 0.0;

float integ = 0.0;
float lastErr = 0.0;
int   outPwm = 0;

// ---- 测试流程 ----
float targets[] = { 150.0, 200.0, 100.0 };
const int N_TARGETS = 3;
const unsigned long HOLD_MS = 8000;      // 每个目标保持 8 秒
int  tIdx = -1;
unsigned long tStart = 0;
unsigned long lastT  = 0;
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

  Serial.println("=== 速度闭环 v1（只有 P）===");
  Serial.println("target / actual / pwm");
  delay(1000);
}

void loop() {
  unsigned long now = millis();

  // ---- 每 HOLD_MS 换一个目标 ----
  if (tIdx < 0 || now - tStart >= HOLD_MS) {
    tIdx++;
    if (tIdx >= N_TARGETS) {
      // 全部跑完，停下，8 秒后从头再来
      stopMotor();
      integ = 0; lastErr = 0; outPwm = 0;
      Serial.println("=== 一轮结束，8 秒后重来 ===");
      delay(8000);
      tIdx = -1;
      return;
    }
    tStart = now;
    integ = 0; lastErr = 0;          // 换目标时清掉历史，避免旧误差拖后腿
    Serial.print("\n--- 新目标 ");
    Serial.print(targets[tIdx], 0);
    Serial.println(" rpm ---");
  }

  // ---- 固定周期跑一次控制 ----
  if (now - lastT < DT_MS) return;
  lastT = now;

  float target = targets[tIdx];

  // 取这一周期的脉冲数，然后清零重新数
  long e;
  noInterrupts();
  e = edges;
  edges = 0;
  interrupts();

  // 脉冲 -> 转速
  float rpm = ((float)e / PULSES_PER_REV) / DT * 60.0;

  // ---- P 控制 ----
  float err = target - rpm;
  integ += err * DT;
  if (integ > 3000) integ = 3000;     // 抗积分饱和：不然误差攒太多，会冲过头
  if (integ < -3000) integ = -3000;
  float deriv = (err - lastErr) / DT;
  lastErr = err;

  float u = Kp * err + Ki * integ + Kd * deriv;
  outPwm = (int)u;
  if (outPwm > 255) outPwm = 255;
  if (outPwm < 0)   outPwm = 0;

  // ---- 输出到电机 ----
  if (outPwm > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, outPwm);
  } else {
    analogWrite(PWMA, 0);
  }

  // ---- 每 200ms 打一行，给绘图器 ----
  if (now - lastPrint >= 200) {
    lastPrint = now;
    Serial.print("target:");
    Serial.print(target, 0);
    Serial.print(",actual:");
    Serial.print(rpm, 1);
    Serial.print(",pwm:");
    Serial.println(outPwm);
  }
}

void stopMotor() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
