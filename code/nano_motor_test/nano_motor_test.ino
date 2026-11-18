/*
 * 电机测试 1：正转 / 停 / 反转 / 停 / 慢速 / 快速
 *
 * 接线表（全部用杜邦线，不用焊）：
 *   TB6612 PWMA  →  Nano D9
 *   TB6612 AIN1  →  Nano D7
 *   TB6612 AIN2  →  Nano D8
 *   TB6612 STBY  →  Nano D4
 *   TB6612 VCC   →  Nano 5V   ┐ 两根线并到同一个 5V 上
 *   TB6612 VM    →  Nano 5V   ┘ （做一根"一分二"的线）
 *   TB6612 GND   →  Nano GND
 *   TB6612 AO1   →  电机的一根线
 *   TB6612 AO2   →  电机的另一根线
 *
 * 注意：VM 接 5V 只是临时测试，电机没劲。真跑车时 VM 接 6V 降压模块。
 */

const int PWMA = 9;    // 速度：PWM 占空比
const int AIN1 = 7;    // 方向 1
const int AIN2 = 8;    // 方向 2
const int STBY = 4;    // 待机脚，必须拉高芯片才工作

// 速度 0~255。先用 150，别一上来就给 255：
// USB 口只能供 500mA，电机启动瞬间电流大，给满容易把 Nano 拉复位。
const int SPEED = 150;

void setup() {
  Serial.begin(115200);
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);   // 拉高 = 退出待机
  stopMotor();

  Serial.println("=== 电机测试开始 ===");
}

void loop() {
  Serial.println("正转");
  forward(SPEED);
  delay(2000);

  Serial.println("停");
  stopMotor();
  delay(1000);

  Serial.println("反转（轮子应该往另一边转）");
  backward(SPEED);
  delay(2000);

  Serial.println("停");
  stopMotor();
  delay(1000);

  Serial.println("慢速正转 speed=100");
  forward(100);
  delay(2000);

  Serial.println("快速正转 speed=200");
  forward(200);
  delay(2000);

  Serial.println("停 3 秒，然后重复");
  stopMotor();
  delay(3000);
}

// 正转
void forward(int spd) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, spd);
}

// 反转
void backward(int spd) {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, spd);
}

// 停：两个方向脚都拉低，速度给 0
void stopMotor() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
