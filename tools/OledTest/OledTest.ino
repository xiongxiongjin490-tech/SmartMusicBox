/* ============================================================
 *  OLED 独立检测程序（占用 RAM 最小，便于隔离问题）
 *  目的：把 OLED 从音乐盒主程序里拆出来单独判断：
 *    1) 总线能不能扫到地址 → 接线 / SDA / SCL / VCC / GND
 *    2) 1024 字节显存能不能申请成功 → RAM 够不够
 *    3) 面板能不能被点亮 → 对比度 / 控制器型号（是否 SH1106）
 *  接线：SDA=A4，SCL=A5，VCC=5V（模块若标 3.3V 就接 3.3V），GND=GND
 *  串口：115200 8N1
 *
 *  串口结论对照：
 *   扫不到 0x3C/0x3D      → 接线 / 电源 / SDA-SCL 接反
 *   扫得到地址但 ready=0  → RAM 不足（显存申请失败）
 *   ready=1 但屏幕全黑    → 对比度 / 控制器不兼容 / 排线松动
 * ============================================================ */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define OLED_W 128
#define OLED_H 64
Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire, -1);

uint8_t ready = 0;
uint8_t oledAddr = 0;

// 剩余可用 SRAM（判断显存能否分得下来）
int freeMem() {
  extern int __heap_start;
  extern int *__brkval;
  int v;
  return (int)&v - (__brkval ? (int)__brkval : (int)&__heap_start);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== OLED 检测开始 ===");
  Serial.print("Free RAM=");
  Serial.println(freeMem());

  Wire.begin();

  // 1. 扫描 I2C 总线上所有应答地址
  Serial.println("--- I2C Scan ---");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found 0x");
      Serial.println(a, HEX);
    }
  }
  Serial.println("--- Scan End ---");

  // 2. 依次尝试 0x3C / 0x3D 初始化；ready=0 只可能是显存申请失败
  ready = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oledAddr = 0x3C;
  if (!ready) {
    ready = oled.begin(SSD1306_SWITCHCAPVCC, 0x3D);
    oledAddr = 0x3D;
  }
  Serial.print("OLED ready=");
  Serial.println(ready);
  Serial.print("OLED addr=0x");
  Serial.println(oledAddr, HEX);

  if (!ready) {
    Serial.println("结论：显存申请失败 → RAM 不足（或屏无应答）");
    pinMode(LED_BUILTIN, OUTPUT);
    return;
  }

  Serial.println("显存申请成功，开始画测试图案...");
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  // 图案一：全亮（整屏白块）
  oled.fillScreen(SSD1306_WHITE);
  oled.display();
  delay(1200);

  // 图案二：棋盘格
  oled.clearDisplay();
  for (int y = 0; y < 8; y++) {
    for (int x = 0; x < 8; x++) {
      if ((x + y) % 2 == 0) oled.fillRect(x * 16, y * 8, 16, 8, SSD1306_WHITE);
    }
  }
  oled.display();
  delay(1200);

  // 图案三：文字 + 剩余 RAM + 地址
  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.println("OLED OK");
  oled.setTextSize(1);
  oled.setCursor(0, 30);
  oled.print("RAM: "); oled.println(freeMem());
  oled.setCursor(0, 44);
  oled.print("ADDR: 0x"); oled.println(oledAddr, HEX);
  oled.display();
}

void loop() {
  // 未就绪：板载 LED 慢闪，提示问题在 RAM / 应答
  if (!ready) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(300);
    return;
  }

  // 就绪：对比度由低到高循环，观察屏幕有没有明暗 / 字出现
  static uint8_t step = 0;
  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setCursor(0, 20);
  oled.println("TEST");
  oled.setTextSize(1);
  oled.setCursor(0, 44);
  oled.print("contrast: "); oled.println(step);
  oled.display();
  oled.ssd1306_command(0x81);          // 设置对比度命令
  oled.ssd1306_command(step * 28);     // 对比度值 0~252
  step++;
  if (step > 9) step = 0;
  delay(700);
}
