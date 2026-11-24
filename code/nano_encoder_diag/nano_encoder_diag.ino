/*
 * 编码器诊断版：把"总边沿数"和"带方向的净值"分开打印
 *
 * 目的：判断到底是"编码器真的只出这么多个脉冲"，
 *       还是"方向判断把一半脉冲扣成了负数"。
 *
 *   edges = A 相每来一个上升沿就 +1，不管方向
 *   net   = 按 B 相判方向后的净值（原来的算法）
 *
 * 正常匀速正转时：edges 和 net 应该差不多一起涨。
 * 如果 edges 涨得比 net 快很多，说明方向判断有问题 → B 相线路有毛病。
 */

const int ENC_A = 2;
const int ENC_B = 3;

volatile long edges = 0;   // 总边沿（不含方向）
volatile long net = 0;     // 带方向的净值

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
  pinMode(ENC_A, INPUT);
  pinMode(ENC_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A), countPulse, RISING);

  Serial.println("=== 编码器诊断 ===");
  Serial.println("慢慢转 5 整圈，看 edges 和 net 各是多少");
}

void loop() {
  static long lastEdge = 0;
  static unsigned long lastMs = 0;

  unsigned long now = millis();
  if (now - lastMs >= 500) {
    noInterrupts();
    long e = edges;
    long n = net;
    interrupts();

    Serial.print("edges=");
    Serial.print(e);
    Serial.print("  net=");
    Serial.print(n);
    Serial.print("   本次增量=");
    Serial.print(e - lastEdge);
    Serial.println();

    lastEdge = e;
    lastMs = now;
  }
}
