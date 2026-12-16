/* ============================================================
 *  红外接收头 · 硬件在线检测（不依赖协议，只看有没有电平跳变）
 *  用途：判断"没反应"是接线/供电问题，还是协议不匹配
 *  接线：OUT → A0，VCC → 5V，GND → GND
 *  串口：115200 8N1
 *
 *  怎么看结果：
 *   每秒打印一行状态：
 *     A0=1  脉冲=0   ← 一直高电平、零跳变：OUT 接错 / 没供上电 / 遥控器没对准
 *     A0=0  脉冲=0   ← 一直低电平：VCC-GND 接反或 OUT 接了地
 *     脉冲数在按遥控器时变大  ← 硬件通了！下面会打印这一帧的脉宽
 *   打印的脉宽序列：
 *     以 9000,4500,560,560... 开头   → NEC，标准遥控器
 *     以 2400,600 之类开头           → 索尼 SIRC
 *     全是 400~900 的抖动            → 荧光灯/太阳光干扰或接触不良
 * ============================================================ */

const uint8_t IR_PIN = A0;

bool     lastLevel = HIGH;
uint32_t lastEdge  = 0;
uint32_t totalPulses = 0;

uint16_t pulses[80];      // 一帧内的脉宽序列（交替：高/低/高/低…）
uint8_t  pc = 0;
uint32_t lastBurstMs = 0;

void setup() {
  Serial.begin(115200);
  pinMode(IR_PIN, INPUT_PULLUP);
  delay(300);
  Serial.println("\n=== 红外接收头 硬件检测 ===");
  Serial.print("A0 空闲电平: ");
  Serial.println(digitalRead(IR_PIN) ? "HIGH（正常，接收头无信号时为高）" : "LOW（异常！接线或供电有问题）");
  Serial.println("现在按遥控器任意键，观察下面脉冲数和脉宽");
  Serial.println("----------------------------------------");
  lastLevel = digitalRead(IR_PIN);
  lastEdge = micros();
}

void flushBurst() {
  if (pc < 4) { pc = 0; return; }
  Serial.print("帧脉宽(us) n=");
  Serial.print(pc);
  Serial.print(" : ");
  for (uint8_t i = 0; i < pc && i < 40; i++) {
    Serial.print(pulses[i]);
    Serial.print(i + 1 == pc || i == 39 ? "" : ",");
  }
  Serial.println(pc > 40 ? " ..." : "");

  // 顺便判定一下像不像 NEC
  if (pc >= 4 && pulses[0] > 8000 && pulses[0] < 10000 && pulses[1] > 4000 && pulses[1] < 5000) {
    Serial.println("  → 判定：NEC 协议（引导 9ms/4.5ms 吻合）");
  } else if (pc >= 2 && pulses[0] > 2000 && pulses[0] < 2600) {
    Serial.println("  → 判定：像是 Sony SIRC（2.4ms 引导）");
  } else {
    Serial.println("  → 判定：非 NEC 时序，脉宽见上");
  }
  pc = 0;
}

void loop() {
  bool s = digitalRead(IR_PIN);

  if (s != lastLevel) {
    uint32_t t = micros();
    uint32_t d = t - lastEdge;
    lastEdge = t;
    lastLevel = s;
    totalPulses++;
    lastBurstMs = millis();

    if (s == LOW) {
      // 刚结束的是高电平；超过 5ms 说明是帧间空闲，重新计一帧
      if (d > 5000) pc = 0;
      if (pc < 80) pulses[pc++] = (uint16_t)min(d, (uint32_t)65535);
    } else {
      // 刚结束的是低电平（红外脉冲本身）
      if (pc < 80) pulses[pc++] = (uint16_t)min(d, (uint32_t)65535);
    }
  }

  // 一帧结束（空闲 40ms 以上）→ 打印这一帧
  if (pc > 0 && millis() - lastBurstMs > 40) flushBurst();

  // 每秒一行状态，确认程序在跑、A0 是什么电平
  static uint32_t st = 0;
  if (millis() - st >= 1000) {
    st = millis();
    Serial.print("状态 A0=");
    Serial.print(digitalRead(IR_PIN) ? '1' : '0');
    Serial.print("  累计跳变=");
    Serial.print(totalPulses);
    Serial.println(totalPulses == 0 ? "  （无任何跳变）" : "");
  }
}