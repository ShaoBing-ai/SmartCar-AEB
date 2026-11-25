/*
 * PWM -> 转速 标定 v2（同时记"边沿数"和"带方向的净计数"）
 *
 * 为什么重写：
 *   v1 里 measure() 开头写了 lastCount = 0，但 pulses 是"程序启动以来的累计值"，
 *   所以每档 PWM 的第一个采样 = 到现在为止的全部脉冲，不是 500ms 内的增量。
 *   → PWM=150 第一行 2033 个脉冲（391 rpm）是假的，物理上不可能。
 *
 * 这一版做两件事：
 *   1. 每档都重新取基准，严格量 1 秒
 *   2. 同时打印两个数：
 *        edges = A 相上升沿总数（不管方向，纯计数）
 *        net   = 带方向的净计数
 *      看 net/edges 的比值就知道方向逻辑对不对：
 *        ≈ +1.0  → 正常，正转
 *        ≈ -1.0  → A/B 接反了，或 B 相悬空
 *        ≈ 0     → B 相在乱抖
 *
 * 接线（不用改）：
 *   PWMA->D9  AIN1->D7  AIN2->D8  STBY->D4
 *   VCC->5V   VM->降压6V   GND->GND   AO1/AO2->电机
 *   编码器 VCC->5V  GND->GND  A->D2  B->D3
 *
 * 运行：PWM 从 0 扫到 255（每档 +25），每档稳 0.9 秒、量 1 秒，然后循环。
 * 轮子必须悬空。
 */

const int PWMA = 9;
const int AIN1 = 7;
const int AIN2 = 8;
const int STBY = 4;

const int ENC_A = 2;
const int ENC_B = 3;

volatile long edges = 0;   // A 相上升沿总数
volatile long net   = 0;   // 带方向（B 为低 +1，B 为高 -1）

const float PULSES_PER_REV = 624.0;
const float WHEEL_CIRC_MM  = 3.14159 * 68.0;

void countPulse() {
  edges++;
  if (digitalRead(ENC_B) == LOW) {
    net++;
  } else {
    net--;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A), countPulse, RISING);

  stopMotor();

  Serial.println("=== PWM -> 转速 标定 v2 ===");
  Serial.println("轮子悬空");
  Serial.println("spd | edges | net  | net/edges | rpm  | m/s");
  Serial.println("----+-------+------+-----------+------+------");
  delay(1500);
}

void loop() {
  for (int spd = 0; spd <= 255; spd += 25) {
    if (spd == 0) {
      stopMotor();
    } else {
      forward(spd);
    }

    // 先让转速稳住，再开始计时
    delay(900);

    long e0, n0, e1, n1;
    noInterrupts();
    e0 = edges; n0 = net;
    interrupts();

    delay(1000);

    noInterrupts();
    e1 = edges; n1 = net;
    interrupts();

    long de = e1 - e0;
    long dn = n1 - n0;

    float ratio = (de == 0) ? 0.0 : (float)dn / (float)de;
    float revPerSec = (de / PULSES_PER_REV) / 1.0;   // 量了 1 秒

    printRow(spd, de, dn, ratio, revPerSec * 60.0,
             revPerSec * (WHEEL_CIRC_MM / 1000.0));
  }

  stopMotor();
  Serial.println("\n=== 一轮结束，8 秒后重来 ===");
  delay(8000);
}

void printRow(int spd, long de, long dn, float ratio,
              float rpm, float ms) {
  Serial.print(" ");
  if (spd < 100) Serial.print(" ");
  if (spd < 10)  Serial.print(" ");
  Serial.print(spd);
  Serial.print(" | ");
  Serial.print(de);
  Serial.print("\t| ");
  Serial.print(dn);
  Serial.print("\t | ");
  Serial.print(ratio, 2);
  Serial.print("\t| ");
  Serial.print(rpm, 1);
  Serial.print(" | ");
  Serial.println(ms, 3);
}

void forward(int spd) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, spd);
}

void stopMotor() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
