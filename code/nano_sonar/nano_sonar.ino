/*
 * HC-SR04 超声波测距（只测，不控制）
 *
 * 接线：
 *   VCC  -> Nano 5V      （还要一个 5V 的分线）
 *   GND  -> Nano GND
 *   Trig -> D13
 *   Echo -> A4
 *
 * 为什么用 D13 / A4：D2~D12 和 A0~A3 全被电机、编码器占了，
 * 只剩 D13、A4、A5 是空着的数字脚（A6/A7 只能当模拟输入，不能 pulseIn）。
 *
 * 波特率 115200，打开串口监视器看数字。
 */

const int TRIG = 13;
const int ECHO = A4;

float readCm() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  // 超时 25ms ≈ 4.3 米，超过就当没测到
  unsigned long us = pulseIn(ECHO, HIGH, 25000);
  if (us == 0) return -1;
  return us * 0.0343 / 2.0;      // 声速 343 m/s，来回除以 2
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(TRIG, LOW);
  Serial.println("=== 超声波测距 ===");
  Serial.println("把障碍物从远往近移，看数字怎么变");
}

void loop() {
  // 连测 5 次取中位数，避开偶发的坏值
  float v[5];
  for (int i = 0; i < 5; i++) {
    v[i] = readCm();
    delay(60);                   // 两次触发之间至少隔 60ms，防止回波串扰
  }
  // 冒泡排序
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4 - i; j++)
      if (v[j] > v[j + 1]) { float t = v[j]; v[j] = v[j + 1]; v[j + 1] = t; }

  float d = v[2];                // 中位数
  if (d < 0) {
    Serial.println("d = ---");
  } else {
    Serial.print("d = ");
    Serial.print(d, 1);
    Serial.println(" cm");
  }
  delay(150);
}
