/*
 * 四个电机一起转（左右两块 TB6612）
 *
 * 接线（Nano ↔ TB6612 1 号板 = 左，2 号板 = 右）：
 *   1号板： AIN1→D7  AIN2→D8   PWMA→D9    ← 左前（AO1/AO2）
 *           BIN1→D11 BIN2→D12  PWMB→D10   ← 左后（BO1/BO2）
 *   2号板： AIN1→A0  AIN2→A1   PWMA→D5    ← 右前（AO1/AO2）
 *           BIN1→A2  BIN2→A3   PWMB→D6    ← 右后（BO1/BO2）
 *   两块板的 STBY 都接 D4（用一分二分线）
 *   两块板的 VCC  都接 5V（用一分二分线）
 *   两块板的 VM   都接 降压 OUT+ (6V)
 *
 * 运行时：前进 2 秒 → 停 1 秒 → 后退 2 秒 → 停 1 秒，循环。
 */

const int STBY = 4;

// ---- 左板 ----
const int L1_IN1 = 7,  L1_IN2 = 8,  L1_PWM = 9;    // 左前
const int L2_IN1 = 11, L2_IN2 = 12, L2_PWM = 10;   // 左后

// ---- 右板 ----
const int R1_IN1 = A0, R1_IN2 = A1, R1_PWM = 5;    // 右前
const int R2_IN1 = A2, R2_IN2 = A3, R2_PWM = 6;    // 右后

// 如果某个轮子转的方向跟别的相反，把对应那行改成 true（不用改接线）
const bool INV_L1 = false;
const bool INV_L2 = false;
const bool INV_R1 = true;
const bool INV_R2 = true;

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

void drive(int spd) {
  setMotor(L1_IN1, L1_IN2, L1_PWM, spd, INV_L1);
  setMotor(L2_IN1, L2_IN2, L2_PWM, spd, INV_L2);
  setMotor(R1_IN1, R1_IN2, R1_PWM, spd, INV_R1);
  setMotor(R2_IN1, R2_IN2, R2_PWM, spd, INV_R2);
}

void setup() {
  pinMode(L1_IN1, OUTPUT); pinMode(L1_IN2, OUTPUT); pinMode(L1_PWM, OUTPUT);
  pinMode(L2_IN1, OUTPUT); pinMode(L2_IN2, OUTPUT); pinMode(L2_PWM, OUTPUT);
  pinMode(R1_IN1, OUTPUT); pinMode(R1_IN2, OUTPUT); pinMode(R1_PWM, OUTPUT);
  pinMode(R2_IN1, OUTPUT); pinMode(R2_IN2, OUTPUT); pinMode(R2_PWM, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);
  Serial.begin(115200);
  Serial.println("=== 四个电机测试 ===");
}

void loop() {
  Serial.println("前进");
  drive(150);
  delay(2000);

  Serial.println("停");
  drive(0);
  delay(1000);

  Serial.println("后退");
  drive(-150);
  delay(2000);

  Serial.println("停");
  drive(0);
  delay(1000);
}
