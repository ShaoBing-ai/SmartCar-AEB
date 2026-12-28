/*
 * 左半边两个电机测试（左前 + 左后）
 *
 * 目的：验证一块 TB6612 的两个通道都能正常驱动电机。
 *
 * 接线（Nano ↔ TB6612 1 号板）：
 *   AIN1→D7   AIN2→D8   PWMA→D9     ← 左前电机（AO1/AO2）
 *   BIN1→D11  BIN2→D12  PWMB→D10    ← 左后电机（BO1/BO2）
 *   STBY→D4
 *   VCC→5V   GND→GND   VM→6V降压  GND(2号)→降压OUT-
 *
 * 编码器这一步不接，先只看轮子转不转。
 *
 * 运行时：两个轮子先正转 2 秒，停 1 秒，再反转 2 秒，循环。
 */

const int AIN1 = 7;
const int AIN2 = 8;
const int PWMA = 9;

const int BIN1 = 11;
const int BIN2 = 12;
const int PWMB = 10;

const int STBY = 4;

void setup() {
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);   // 使能，两块板子才工作
  Serial.begin(115200);
  Serial.println("=== 左半边两个电机测试 ===");
}

void forward(int spd) {
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);  analogWrite(PWMA, spd);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);  analogWrite(PWMB, spd);
}

void backward(int spd) {
  digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); analogWrite(PWMA, spd);
  digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); analogWrite(PWMB, spd);
}

void stopMotor() {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); analogWrite(PWMA, 0);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW); analogWrite(PWMB, 0);
}

void loop() {
  Serial.println("正转");
  forward(150);
  delay(2000);

  Serial.println("停");
  stopMotor();
  delay(1000);

  Serial.println("反转");
  backward(150);
  delay(2000);

  Serial.println("停");
  stopMotor();
  delay(1000);
}
