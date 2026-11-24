/*
 * PWM → 转速 标定（开环特性）
 *
 * 目的：让电机自己转，测出"给多少 PWM，实际跑多少 rpm / m/s"。
 *
 * 为什么要这个：
 *   1. 手转轮子不可重复（快慢没准、打滑、数圈不准），电机转才是稳定的测试条件
 *   2. 后面做 PID 需要知道"这个车满速大概能跑多快"
 *   3. 会看到 PWM 和转速不成正比 —— 低速段有死区，这是真实电机的特性
 *
 * 接线（和之前一样，不用改）：
 *   PWMA→D9  AIN1→D7  AIN2→D8  STBY→D4
 *   VCC→5V（逻辑）   VM→降压6V（电机）   GND→GND  GND→GND   AO1/AO2→电机
 *   编码器 VCC→5V  GND→GND  A→D2  B→D3
 *
 * 运行时会依次跑 PWM=100 / 150 / 200，每档 3 秒，然后循环。
 * 记得把轮子悬空（别让它顶在桌上）。
 */

const int PWMA = 9;
const int AIN1 = 7;
const int AIN2 = 8;
const int STBY = 4;

const int ENC_A = 2;
const int ENC_B = 3;

volatile long pulses = 0;

// 每转脉冲数：13 线 × 减速比 48
const float PULSES_PER_REV = 624.0;
// 轮子周长 (mm)：外径 68mm
const float WHEEL_CIRC_MM = 3.14159 * 68.0;

void countPulse() {
  if (digitalRead(ENC_B) == LOW) {
    pulses++;
  } else {
    pulses--;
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
  Serial.println("=== PWM -> 转速 标定 ===");
  Serial.println("轮子悬空，别顶在桌上");
}

void loop() {
  for (int spd = 100; spd <= 200; spd += 50) {   
    Serial.print("\n--- PWM = ");
    Serial.println(spd);

    forward(spd);
    measure(3000);         // 转 3 秒，期间每 500ms 打一行

    stopMotor();
    Serial.println("(停 1 秒)");
    delay(1000);
  }

  Serial.println("\n=== 一轮结束，5 秒后重来 ===");
  stopMotor();
  delay(5000);
}

// 电机保持转动 ms 毫秒，期间每 500ms 打印一次瞬时转速
void measure(unsigned long ms) {
  unsigned long t0 = millis();
  unsigned long lastPrint = t0;
  long lastCount = 0;

  while (millis() - t0 < ms) {
    if (millis() - lastPrint >= 500) {
      noInterrupts();
      long cur = pulses;
      interrupts();

      long delta = cur - lastCount;
      lastCount = cur;
      lastPrint = millis();

      float revPerSec = (delta / PULSES_PER_REV) / 0.5;

      Serial.print("  rpm=");
      Serial.print(revPerSec * 60.0, 1);
      Serial.print("   m/s=");
      Serial.print(revPerSec * (WHEEL_CIRC_MM / 1000.0), 3);
      Serial.print("   (500ms 内 ");
      Serial.print(delta);
      Serial.println(" 个脉冲)");
    }
  }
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
