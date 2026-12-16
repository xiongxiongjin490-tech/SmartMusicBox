/* ============================================================
 *  红外接收头 · 四脚同监（A0~A3 哪个脚上真的有跳变）
 *  接线：OUT → A0（若插错，本程序会告诉你实际在哪个脚）
 *        VCC → 5V，GND → GND
 *  串口：115200 8N1
 *
 *  结果判读：
 *    某脚跳变数随按键增长  → OUT 实际插在这个脚，程序里改 IR_PIN 即可
 *    四脚全 0、全是 1      → 接收头没供电 / 模块坏 / 遥控器不是红外
 *    用杜邦线把 A0 与 GND 短暂短接一下：
 *       A0 跳变数立刻涨     → 引脚和程序都正常，问题在接收头到 A0 之间
 *       A0 一点不涨         → 引脚接错位置（不是真正的 A0）或板子该脚损坏
 * ============================================================ */

const uint8_t NP = 4;
const uint8_t PINS[NP] = { A0, A1, A2, A3 };
const char*   NAMES[NP] = { "A0", "A1", "A2", "A3" };

bool     lv[NP];
uint32_t edges[NP];

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== 红外 四脚同监 ===");
  for (uint8_t i = 0; i < NP; i++) {
    pinMode(PINS[i], INPUT_PULLUP);
    lv[i] = digitalRead(PINS[i]);
    edges[i] = 0;
  }
  Serial.print("初始电平: ");
  for (uint8_t i = 0; i < NP; i++) {
    Serial.print(NAMES[i]); Serial.print('=');
    Serial.print(lv[i] ? '1' : '0'); Serial.print("  ");
  }
  Serial.println();
  Serial.println("现在按遥控器任意键；也可以把 A0 与 GND 短接一下做自检");
  Serial.println("----------------------------------------");
}

void loop() {
  for (uint8_t i = 0; i < NP; i++) {
    bool s = digitalRead(PINS[i]);
    if (s != lv[i]) { lv[i] = s; edges[i]++; }
  }

  static uint32_t st = 0;
  if (millis() - st >= 1000) {
    st = millis();
    for (uint8_t i = 0; i < NP; i++) {
      Serial.print(NAMES[i]); Serial.print('=');
      Serial.print(digitalRead(PINS[i]) ? '1' : '0');
      Serial.print('('); Serial.print(edges[i]); Serial.print(")  ");
    }
    Serial.println();
  }
}
