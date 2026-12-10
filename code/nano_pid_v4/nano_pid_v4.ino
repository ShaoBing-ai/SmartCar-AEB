/*
 * 速度闭环 v4 —— 把积分加"狠"一点，让它追得快
 *
 * 为什么跳过 v3：
 *   你跑的还是 v2（表头写着"速度闭环 v2"），所以没看到分隔线。
 *   但 v2 的日志已经把问题回答清楚了，而且结论是好消息——
 *   不是坏了，是**太慢了**。
 *
 * 从日志里读出来的三件事：
 *   目标 150：integ 从 7.5 一路涨到 127.4，actual 从 113.5 爬到 140.4，**一直在追，没停**
 *   目标 200：integ 涨到 199.2，actual 追到 198.1，**基本追上了**
 *   目标 100：integ 从 204.8 慢慢退到 143.8，actual 从 194 落到 105.8，**也收住了**
 *
 *   所以 P+I 的结构是对的，积分也在正常工作，没被冻结。
 *   唯一的问题是：**积分攒得太慢**。
 *   err 约 30 时 integ 每秒只涨 21~25（因为起步那几秒输出顶到 255，积分被冻住），
 *   而目标 150 需要 integ 攒到约 127，于是要五六秒才到位——前面的 8 秒窗口根本不够。
 *
 * 这一版只动两个数：
 *   Ki        0.8 -> 2.5    积分作用强 3 倍，同样的 err 攒得快 3 倍
 *   INTEG_MAX 300 -> 120     积分上限跟着收缩
 *
 * 为什么 INTEG_MAX 必须一起改：
 *   最终输出 = Kp*err + Ki*integ。
 *   Ki 变成 2.5 后，integ 只要到 102，光积分项就是 255——直接把输出顶满。
 *   沿用 300 的话，积分能单独给出 750，远超 PWM 上限，
 *   等于给了一个"无论如何都会打满"的权限，抗饱和就形同虚设。
 *   120 * 2.5 = 300，刚好覆盖 0~255 全程，够用又不失控。
 *
 * 接线（完全不用改）：
 *   PWMA->D9  AIN1->D7  AIN2->D8  STBY->D4
 *   VCC->5V   VM->降压6V   GND->GND   AO1/AO2->电机
 *   编码器 VCC->5V  GND->GND  A->D2
 *
 * 操作：
 *   1. 用 IDE 打开 文件 -> 打开 -> code\nano_pid_v4\nano_pid_v4.ino
 *   2. 上传
 *   3. 串口监视器 115200，轮子悬空，等它跑完三轮（约 45 秒）
 *   4. 截图，重点看 actual 是不是在 3~4 秒内就贴上 target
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
float Ki = 2.5;      // 0.8 -> 2.5
float Kd = 0.0;

float integ = 0.0;
float lastErr = 0.0;
bool  lastSaturated = false;
int   outPwm = 0;

const float INTEG_MAX = 120.0;   // 300 -> 120

// ---- 测试流程 ----
float targets[] = { 150.0, 200.0, 100.0 };
const int N_TARGETS = 3;
const unsigned long HOLD_MS = 12000;
const unsigned long SETTLE_MS = 6000;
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

  Serial.println("=== 速度闭环 v4（Ki 0.8 -> 2.5，上限 300 -> 120）===");
  Serial.println("看 actual 多久贴上 target；第 6 秒有分隔线");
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

  bool froze = lastSaturated;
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
  }
}

void stopMotor() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
