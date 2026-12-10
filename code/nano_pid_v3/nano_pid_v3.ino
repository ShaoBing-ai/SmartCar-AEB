/*
 * 速度闭环 v3 —— 先把每一项分开看清楚，再调参
 *
 * 为什么要有这一版：
 *   跑 v2 的时候看到"目标 150，实际只有 118，pwm 停在 100 左右"。
 *   但从这一行数据看不出问题出在哪：
 *     - 是 Kp 给的量不够？
 *     - 还是积分根本没攒起来？
 *     - 还是攒起来了但被限幅卡住？
 *   三个可能，一个行号都定位不了。所以先把 P 项和 I 项分别打印出来。
 *
 * 这一版相比 v2 只改了三处：
 *   1. 每行多打印 err / p项 / i项，看谁短
 *   2. 保持时间 8 秒改 12 秒，让积分有时间攒
 *   3. 到第 6 秒时打印一条"应该稳定了"的分隔线，方便你截取稳太原来看
 *
 * 参数一个都没动：Kp=3.0  Ki=0.8  Kd=0
 *
 * 接线（和之前完全一样，不用改）：
 *   PWMA->D9  AIN1->D7  AIN2->D8  STBY->D4
 *   VCC->5V   VM->降压6V   GND->GND   AO1/AO2->电机
 *   编码器 VCC->5V  GND->GND  A->D2
 *
 * 操作：
 *   1. 上传
 *   2. 打开串口监视器（Ctrl+Shift+M），波特率 115200
 *   3. 轮子悬空，等它自己跑三轮（约 40 秒）
 *   4. 把每个目标"第 6 秒之后"的三五行贴给我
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

// ---- 参数（这一版不动）----
float Kp = 3.0;
float Ki = 0.8;
float Kd = 0.0;

float integ = 0.0;
float lastErr = 0.0;
bool  lastSaturated = false;
int   outPwm = 0;

const float INTEG_MAX = 300.0;

// ---- 测试流程 ----
float targets[] = { 150.0, 200.0, 100.0 };
const int N_TARGETS = 3;
const unsigned long HOLD_MS = 12000;    // 8 秒 -> 12 秒
const unsigned long SETTLE_MS = 6000;   // 到这个时刻打印分隔线
bool settleMarked = false;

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

  Serial.println("=== 速度闭环 v3（分开打印 P 项和 I 项）===");
  Serial.println("每轮 12 秒，第 6 秒会打一条 ---------- 分隔线");
  delay(1500);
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
    settleMarked = false;
    lastErr = 0;
    Serial.print("\n--- 新目标 ");
    Serial.print(targets[tIdx], 0);
    Serial.println(" rpm ---");
  }

  // 到第 6 秒打一条分隔线，方便你只截取"应该已经稳了"的那一段
  if (!settleMarked && now - tStart >= SETTLE_MS) {
    settleMarked = true;
    Serial.println("---------- 以下应该是稳态 ----------");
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
  bool froze = lastSaturated;     // 记下这一次积分到底有没有被冻住
  if (!lastSaturated) {
    integ += err * DT;
    float lim = INTEG_MAX;
    if (integ >  lim) integ =  lim;
    if (integ < -lim) integ = -lim;
  }

  float deriv = (err - lastErr) / DT;
  lastErr = err;

  float pTerm = Kp * err;
  float iTerm = Ki * integ;
  float u = pTerm + iTerm + Kd * deriv;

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

  // 每 250 ms 打一行，四列足够判断：err 有多大、P 给了多少、I 给了多少、积分冻没冻
  if (now - lastPrint >= 250) {
    lastPrint = now;
    Serial.print("tgt:");
    Serial.print(target, 0);
    Serial.print(" act:");
    Serial.print(rpm, 1);
    Serial.print(" err:");
    Serial.print(err, 1);
    Serial.print(" P:");
    Serial.print(pTerm, 1);
    Serial.print(" I:");
    Serial.print(iTerm, 1);
    Serial.print(" pwm:");
    Serial.print(outPwm);
    Serial.print(" integ:");
    Serial.print(integ, 1);
    Serial.print(" ");
    Serial.println(froze ? "FROZEN" : "ok");

    // FROZEN = 上一帧输出顶到 0 或 255，积分被停住了。
    // 稳态时如果一直是 FROZEN，说明输出卡在饱和区，积分永远涨不上去。
  }
}

void stopMotor() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
