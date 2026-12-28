/*
 * 编码器测试：用手转轮子，串口看数字变不变
 *
 * 目的：验证编码器接线对不对。这一步电机不转，最安全。
 *
 * 接线表（编码器那 4 根细线）：
 *   编码器 VCC  →  Nano 5V 分线   （编码器支持 3.3~5V，3V3 针正好空着）
 *   编码器 GND  →  Nano GND
 *   编码器 A 相 →  Nano D2    （D2 是中断 0）
 *   编码器 B 相 →  Nano D3    （D3 是中断 1）
 *
 * 为什么 A/B 要接 D2/D3：
 *   Nano（ATmega328P）只有这两个脚能接"外部中断"。
 *   编码器一秒能出上千个脉冲，用普通循环去读会漏掉大半。
 *   中断是"引脚一变就立刻打断主程序记账"，一个都不会漏。
 *
 * 自己转轮子，手转一圈应该看到计数变化 ≈ 624。
 */

const int ENC_A = 2;
const int ENC_B = 3;

// volatile：这个变量会在中断里被改，编译器不许把它优化进寄存器
volatile long pulses = 0;

// 每转脉冲数 = 编码器线数 13 × 减速比 48 = 624（只数 A 相上升沿）
const float PULSES_PER_REV = 624.0;
// 轮子周长 (mm)：型号写的是外径 68mm
const float WHEEL_CIRC_MM = 3.14159 * 68.0;

// A 相每来一个上升沿，进一次这个函数
void countPulse() {
  // 读 B 相电平判断方向：A 上升沿时 B 为低 → 正转
  if (digitalRead(ENC_B) == LOW) {
    pulses++;
  } else {
    pulses--;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_A), countPulse, RISING);

  Serial.println("=== 编码器测试 ===");
  Serial.println("把轮子拿起来，用手慢慢转，看下面的数字");
}

void loop() {
  static long lastCount = 0;
  static unsigned long lastMs = 0;

  unsigned long now = millis();

  // 每 500 毫秒算一次
  if (now - lastMs >= 500) {
    // 读多字节变量时先关中断，避免读到一半被中断改掉
    noInterrupts();
    long cur = pulses;
    interrupts();

    long delta = cur - lastCount;
    lastCount = cur;
    lastMs = now;

    // 500ms 内的转速
    float revPerSec = (delta / PULSES_PER_REV) / 0.5;
    float rpm = revPerSec * 60.0;
    float speed = revPerSec * (WHEEL_CIRC_MM / 1000.0);  // m/s

    Serial.print("计数=");
    Serial.print(cur);
    Serial.print("   转速=");
    Serial.print(rpm, 1);
    Serial.print(" rpm   线速度=");
    Serial.print(speed, 3);
    Serial.println(" m/s");
  }
}
