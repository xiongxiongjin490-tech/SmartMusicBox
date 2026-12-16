/* ============================================================
 *  智能音乐盒 · Arduino 下位机（v4.3）
 *  无源蜂鸣器 + 4×4 物理键盘 + SSD1306 OLED + 红外遥控器 + RGB 氛围灯
 *
 *  引脚：
 *    蜂鸣器  D5            红外 OUT  D11（VCC→5V，GND→GND）
 *    键盘行  D2 D3 D4 D6   键盘列    D7 D8 D9 D10
 *    OLED    A4(SDA) A5(SCL)
 *    氛围灯  V→5V(共阳)  R→A0  G→A1  B→A2
 *
 *  红外遥控（17 键 NEC 遥控器，码值按实测记录）：
 *    1 2 3  → 0x45 0x46 0x47     4 5 6 → 0x44 0x40 0x43
 *    7 8 9  → 0x07 0x15 0x09     OK   → 0x1C（播放 / 中断 / 续播）
 *    1~9 按下时发出对应打击板单音（对应 16 键表的前 9 个音），并向网页回传 KEY,频率
 *    其余 * 0 # 上下左右 暂未绑定，串口仍会打印 IR,CMD=0xXX 便于补绑
 *
 *  串口 115200 8N1
 *    PC → 板：NOTE,频率,时长 / END / PLAY / STOP / CLEAR / BEEP,频率,时长
 *              VOL,0~100 / FIG,0|1 / LED,0|1 / LED,T / VER
 *    板 → PC：STATE,PLAY,起始音序号 | STATE,STOP · NOTE,序号 · KEY,频率
 *              VOL,n · FIG,n · LED,n · VER,4.3 · ALIVE 秒 · IR,CMD=0x45
 * ============================================================ */

#include <Wire.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>

// ---------------- 引脚定义 ----------------
const int BUZZER = 5;    // 无源蜂鸣器
const int IR_PIN = 11;   // D11 = PB3 = PCINT3（红外 OUT）

/* ---------------- 氛围灯：4 脚 RGB 直插灯，三路 PWM 混色 ----------------
 * 这类灯是 V / R / G / B 四个脚（V 是公共脚），不是 WS2812 那种单总线灯珠：
 * 它没有芯片，三路颜色各自用电平/占空比调亮度，三路一起亮才是混色。
 *   V   = 公共脚：共阳接 5V、共阴接 GND（下面 RGB_ANODE 决定点亮极性）
 *   R/G/B = 接 A0 / A1 / A2，每路必须串 220~330Ω 限流电阻（裸灯珠不串必烧）
 *
 * 亮度靠软件 PWM：D3/D5/D6/D9/D10/D11 全被键盘、蜂鸣器、红外占完了，
 * 剩下的 A0~A2 没有硬件 PWM，所以用 Timer2 定时中断做 32 级软件 PWM
 * （A0~A2 是 PORTC 的 PC0~PC2，中断里直接写端口，速度够快）。
 * ---------------------------------------------------------------------- */
const uint8_t PIN_R = A0;          // PC0
const uint8_t PIN_G = A1;          // PC1
const uint8_t PIN_B = A2;          // PC2
const bool    RGB_ANODE = true;    // true=共阳（V 接 5V，引脚拉低点亮）；共阴接法改成 false

int      showFreq = 0;             // 当前发声频率（OLED 与氛围灯共用）
const uint8_t LAMP_MAX = 80;       // 亮度上限（0~255）
bool     lampOn   = true;          // 网页可开关
uint8_t  lampHue  = 20;            // 色相 0~255
uint8_t  lampLevel= 10;            // 当前亮度
bool     lampHit  = false;         // 刚起了一个音（打脉冲）
unsigned long lampMs = 0;
bool     lampDirty = true;         // 需要立刻刷一帧（开关灯时用）

volatile uint8_t lampNow[3] = { 0, 0, 0 };   // 三路实际亮度（PWM 中断读它）

// 4×4 矩阵键盘（放 Flash，不占 RAM）
const uint8_t ROWS[4] PROGMEM = { 2, 3, 4, 6 };
const uint8_t COLS[4] PROGMEM = { 7, 8, 9, 10 };

/* ---------------- 蜂鸣器：可调音量的自定义发音 ----------------
 * 不用 tone()（它固定 50% 占空比，没法改音量）。
 * 这里用 Timer1 CTC：OCR1A 定周期（=音高），OCR1B 定占空比（=音量）。
 * 两个比较中断里手动翻转 D5：周期起点拉高、到占空比点拉低。
 * 方波的基波幅度 ∝ sin(π·D)，D=50% 最响，所以音量 0~100 映射到占空比 0~50%。
 * 引脚仍是 D5，不需要改接线。
 * ---------------------------------------------------------- */
uint8_t  volume   = 100;        // 0~100，100 = 与原来 tone() 一样响

/* 音量 → 占空比千分比对照表（0~100 分 11 档，档间线性插值）
 * 按 0.5% ~ 50% 近似对数分布（对应约 -36dB ~ 0dB），
 * 这样滑块在中低档的差别也听得出来；直接线性映射到 0~50% 时
 * 100 与 50 只差 3dB，几乎听不出变化。
 * 千分比 = 占空比 × 10，例如 500 表示 50%（最响）、40 表示 4%。 */
const uint16_t VOL_DUTY[11] PROGMEM = { 5, 8, 12, 18, 27, 40, 61, 94, 144, 230, 500 };
uint16_t buzFreq  = 0;          // 当前发声频率，0=静音
volatile bool buzRun = false;

ISR(TIMER1_COMPA_vect) { if (buzRun) PORTD |=  (1 << 5); }   // 周期开始 → 拉高
ISR(TIMER1_COMPB_vect) { PORTD &= ~(1 << 5); }               // 到占空比 → 拉低

// 当前音量对应的占空比千分比（档间插值）
uint16_t dutyPermille() {
  uint8_t i = volume / 10;
  uint8_t r = volume - i * 10;
  if (i >= 10) return pgm_read_word(&VOL_DUTY[10]);       // 100 → 500‰
  uint16_t a = pgm_read_word(&VOL_DUTY[i]);
  uint16_t b = pgm_read_word(&VOL_DUTY[i + 1]);
  return a + (uint32_t)(b - a) * r / 10;
}

void buzApply(uint16_t f) {
  if (f < 200) f = 200;                                  // 低于 200Hz 听不见且周期溢出
  uint32_t top = (F_CPU / (uint32_t)f) - 1;              // 预分频 1
  if (top > 65500UL) top = 65500UL;
  uint32_t duty = top * dutyPermille() / 1000;           // 500‰ → 50% 占空比（最响）
  if (duty < 1) duty = 1;                                // 占空比 0 就是无声，至少留 1 个计数
  if (duty >= top) duty = top - 1;

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A  = (uint16_t)top;
  OCR1B  = (uint16_t)duty;
  TIFR1  = (1 << OCF1A) | (1 << OCF1B);
  TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B);
  buzRun = true;
  TCCR1B = (1 << WGM12) | (1 << CS10);                   // CTC，TOP=OCR1A，预分频 1
}

void buzSilence() {
  buzRun = false;
  buzFreq = 0;
  TIMSK1 = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  PORTD &= ~(1 << 5);
}

void buzTone(uint16_t f) {
  if (f == 0 || volume == 0) { buzSilence(); return; }
  pinMode(BUZZER, OUTPUT);
  buzFreq = f;
  buzApply(f);
}

// 音量改变：正在发声就按新占空比重启，静音状态什么都不做
void buzSetVolume(uint8_t v) {
  if (v > 100) v = 100;
  volume = v;
  if (buzFreq) {
    if (volume == 0) buzSilence();
    else             buzApply(buzFreq);
  }
}

// 16 键频率 / 音名（放 Flash，不占 RAM）
const uint16_t KEY_FREQ[4][4] PROGMEM = {
  { 262, 294, 330, 349 },   // C4 D4 E4 F4   1 2 3 4
  { 392, 440, 494, 523 },   // G4 A4 B4 C5   5 6 7 8
  { 587, 659, 698, 784 },   // D5 E5 F5 G5   9 10 11 12
  { 880, 988, 1047, 1175 }  // A5 B5 C6 D6   13 14 15 16
};
const char KEY_NAME[4][4][4] PROGMEM = {
  {"C4","D4","E4","F4"},
  {"G4","A4","B4","C5"},
  {"D5","E5","F5","G5"},
  {"A5","B5","C6","D6"}
};

uint8_t freqToIndex(uint16_t f) {          // 频率 → 0~15 平索引，找不到返回 0xFF（休止）
  for (uint8_t i = 0; i < 16; i++)
    if (pgm_read_word(&KEY_FREQ[i >> 2][i & 3]) == f) return i;
  return 0xFF;
}
uint16_t indexFreq(uint8_t idx) {          // 索引 → 频率，0xFF 返回 0（休止）
  if (idx == 0xFF) return 0;
  return pgm_read_word(&KEY_FREQ[idx >> 2][idx & 3]);
}

/* ---------------- OLED 精简驱动（自写，不用 Adafruit 库） ----------------
 * 按"页"直接写屏，只用 128 字节行缓冲，全程无 malloc。
 * 接线：SDA=A4，SCL=A5，地址 0x3C（备 0x3D）
 * ---------------------------------------------------------------------- */
uint8_t  oledAddr  = 0x3C;
bool     oledReady = false;
unsigned long oledMs = 0;
uint8_t  lineBuf[128];          // 单页 128 像素缓冲
uint8_t  sprBuf[4][32];         // 32×32 右半屏画布（4 页 × 32 列 = 128B）
uint8_t  oledMode = 0;          // 右半屏显示内容：0=跳舞小人，1=音符跳动（网页可切换）

// 5×7 点阵字库：ASCII 0x20~0x7E，每字符 5 列（放 Flash）
const uint8_t FONT5X7[] PROGMEM = {
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x5F,0x00,0x00,0x00,0x07,0x00,0x07,0x00,
  0x14,0x7F,0x14,0x7F,0x14,0x24,0x2A,0x7F,0x2A,0x12,0x23,0x13,0x08,0x64,0x62,
  0x36,0x49,0x56,0x20,0x50,0x00,0x08,0x07,0x03,0x00,0x00,0x1C,0x22,0x41,0x00,
  0x00,0x41,0x22,0x1C,0x00,0x2A,0x1C,0x7F,0x1C,0x2A,0x08,0x08,0x3E,0x08,0x08,
  0x00,0x80,0x70,0x30,0x00,0x08,0x08,0x08,0x08,0x08,0x00,0x00,0x60,0x60,0x00,
  0x20,0x10,0x08,0x04,0x02,0x3E,0x51,0x49,0x45,0x3E,0x00,0x42,0x7F,0x40,0x00,
  0x72,0x49,0x49,0x49,0x46,0x21,0x41,0x49,0x4D,0x33,0x18,0x14,0x12,0x7F,0x10,
  0x27,0x45,0x45,0x45,0x39,0x3C,0x4A,0x49,0x49,0x31,0x41,0x21,0x11,0x09,0x07,
  0x36,0x49,0x49,0x49,0x36,0x46,0x49,0x49,0x29,0x1E,0x00,0x00,0x14,0x00,0x00,
  0x00,0x40,0x34,0x00,0x00,0x00,0x08,0x14,0x22,0x41,0x14,0x14,0x14,0x14,0x14,
  0x00,0x41,0x22,0x14,0x08,0x02,0x01,0x59,0x09,0x06,0x3E,0x41,0x5D,0x59,0x4E,
  0x7C,0x12,0x11,0x12,0x7C,0x7F,0x49,0x49,0x49,0x36,0x3E,0x41,0x41,0x41,0x22,
  0x7F,0x41,0x41,0x41,0x3E,0x7F,0x49,0x49,0x49,0x41,0x7F,0x09,0x09,0x09,0x01,
  0x3E,0x41,0x41,0x51,0x73,0x7F,0x08,0x08,0x08,0x7F,0x00,0x41,0x7F,0x41,0x00,
  0x20,0x40,0x41,0x3F,0x01,0x7F,0x08,0x14,0x22,0x41,0x7F,0x40,0x40,0x40,0x40,
  0x7F,0x02,0x1C,0x02,0x7F,0x7F,0x04,0x08,0x10,0x7F,0x3E,0x41,0x41,0x41,0x3E,
  0x7F,0x09,0x09,0x09,0x06,0x3E,0x41,0x51,0x21,0x5E,0x7F,0x09,0x19,0x29,0x46,
  0x26,0x49,0x49,0x49,0x32,0x03,0x01,0x7F,0x01,0x03,0x3F,0x40,0x40,0x40,0x3F,
  0x1F,0x20,0x40,0x20,0x1F,0x3F,0x40,0x38,0x40,0x3F,0x63,0x14,0x08,0x14,0x63,
  0x03,0x04,0x78,0x04,0x03,0x61,0x59,0x49,0x4D,0x43,0x00,0x7F,0x41,0x41,0x41,
  0x02,0x04,0x08,0x10,0x20,0x00,0x41,0x41,0x41,0x7F,0x04,0x02,0x01,0x02,0x04,
  0x40,0x40,0x40,0x40,0x40,0x00,0x03,0x07,0x08,0x00,0x20,0x54,0x54,0x78,0x40,
  0x7F,0x28,0x44,0x44,0x38,0x38,0x44,0x44,0x44,0x28,0x38,0x44,0x44,0x28,0x7F,
  0x38,0x54,0x54,0x54,0x18,0x00,0x08,0x7E,0x09,0x02,0x18,0xA4,0xA4,0x9C,0x78,
  0x7F,0x08,0x04,0x04,0x78,0x00,0x44,0x7D,0x40,0x00,0x20,0x40,0x40,0x3D,0x00,
  0x7F,0x10,0x28,0x44,0x00,0x00,0x41,0x7F,0x40,0x00,0x7C,0x04,0x78,0x04,0x78,
  0x7C,0x08,0x04,0x04,0x78,0x38,0x44,0x44,0x44,0x38,0xFC,0x18,0x24,0x24,0x18,
  0x18,0x24,0x24,0x18,0xFC,0x7C,0x08,0x04,0x04,0x08,0x48,0x54,0x54,0x54,0x24,
  0x04,0x04,0x3F,0x44,0x24,0x3C,0x40,0x40,0x20,0x7C,0x1C,0x20,0x40,0x20,0x1C,
  0x3C,0x40,0x30,0x40,0x3C,0x44,0x28,0x10,0x28,0x44,0x4C,0x90,0x90,0x90,0x7C,
  0x44,0x64,0x54,0x4C,0x44,0x00,0x08,0x36,0x41,0x00,0x00,0x00,0x77,0x00,0x00,
  0x00,0x41,0x36,0x08,0x00,0x02,0x01,0x02,0x04,0x02,
};

void oledCmd(uint8_t c) {
  Wire.beginTransmission(oledAddr);
  Wire.write((uint8_t)0x00);
  Wire.write(c);
  Wire.endTransmission();
}
bool oledProbe(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}
void oledInit() {
  if (oledProbe(0x3C))      oledAddr = 0x3C;
  else if (oledProbe(0x3D)) oledAddr = 0x3D;
  else { oledReady = false; return; }

  static const uint8_t PROGMEM seq[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
  };
  for (uint8_t i = 0; i < sizeof(seq); i++) oledCmd(pgm_read_byte(&seq[i]));
  oledReady = true;
  for (uint8_t p = 0; p < 8; p++) { memset(lineBuf, 0, 128); oledSetPage(p, 0); oledFlush(); }
}
void oledSetPage(uint8_t page, uint8_t col) {
  oledCmd(0xB0 | (page & 0x07));
  oledCmd(0x00 | (col & 0x0F));
  oledCmd(0x10 | ((col >> 4) & 0x0F));
}
void oledFlush() {                        // 128B 分 8 段发（I2C 缓冲只有 32B）
  for (uint8_t i = 0; i < 128; i += 16) {
    Wire.beginTransmission(oledAddr);
    Wire.write((uint8_t)0x40);
    for (uint8_t k = 0; k < 16; k++) Wire.write(lineBuf[i + k]);
    Wire.endTransmission();
  }
}
void oledWriteHalf(uint8_t page, uint8_t col, uint8_t* buf, uint8_t n) {
  oledSetPage(page, col);
  for (uint8_t i = 0; i < n; i += 16) {
    Wire.beginTransmission(oledAddr);
    Wire.write((uint8_t)0x40);
    for (uint8_t k = 0; k < 16; k++) Wire.write(buf[i + k]);
    Wire.endTransmission();
  }
}
// 左半屏（0~63 列）写一行文字，最多 10 个字符
void oledTextLeft(uint8_t page, const char* s) {
  if (!oledReady) return;
  memset(lineBuf, 0, 64);
  uint8_t pos = 0;
  for (uint8_t i = 0; s[i] && pos + 5 <= 64; i++) {
    char ch = s[i];
    if (ch < 0x20 || ch > 0x7E) ch = '?';
    const uint8_t* g = &FONT5X7[(ch - 0x20) * 5];
    for (uint8_t k = 0; k < 5; k++) lineBuf[pos + k] = pgm_read_byte(g + k);
    lineBuf[pos + 5] = 0;
    pos += 6;
  }
  oledWriteHalf(page, 0, lineBuf, 64);
}

/* ---------------- 右半屏：跳舞小人（32×32，程序化绘制） ---------------- */
void sPix(int x, int y, bool on) {
  if (x < 0 || x > 31 || y < 0 || y > 31) return;
  if (on) sprBuf[y >> 3][x] |=  (uint8_t)(1 << (y & 7));
  else    sprBuf[y >> 3][x] &= ~(uint8_t)(1 << (y & 7));
}
void sLine(int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    sPix(x0, y0, true);
    if (x0 == x1 && y0 == y1) break;
    int e2 = err << 1;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}
void sDisc(int cx, int cy, int r) {
  for (int yy = -r; yy <= r; yy++)
    for (int xx = -r; xx <= r; xx++)
      if (xx * xx + yy * yy <= r * r + 1) sPix(cx + xx, cy + yy, true);
}
/* 姿势表格式：{左臂端点x,左臂端点y, 右臂端点x,右臂端点y,
 *             左腿端点x,左腿端点y, 右腿端点x,右腿端点y}
 * 坐标系：0~31；头心(16,5)，肩(16,12)，髋(16,22)，脚底 y=30
 * bob[帧]：上半身整体升降像素（正=下沉，负=抬起），腿脚不动，做出呼吸感
 * ------------------------------------------------------------------ */

// 待机（休息）：双臂自然垂在身侧，只有轻微呼吸起伏与手臂轻摆
const int8_t POSE_IDLE[4][8] PROGMEM = {
  { 12, 25, 20, 25, 13, 30, 19, 30 },   // 帧0 站直
  { 11, 24, 21, 26, 13, 30, 19, 30 },   // 帧1 左臂微抬、右臂微沉
  { 12, 25, 20, 25, 13, 30, 19, 30 },   // 帧2 站直（配合 bob 呼吸）
  { 13, 26, 19, 24, 13, 30, 19, 30 }    // 帧3 反向轻摆
};
const int8_t BOB_IDLE[4] PROGMEM = { 0, 0, 1, 0 };

// 街舞：8 帧大动作，举手、展臂、提膝、双拳上冲
const int8_t POSE_DANCE[8][8] PROGMEM = {
  {  7,  4, 25,  4, 12, 30, 20, 30 },   // 0 双手举高（raise the roof）
  {  5, 13, 27, 13,  8, 30, 24, 30 },   // 1 双臂平伸 + 大跨步
  {  9, 17, 24,  3, 11, 30, 21, 30 },   // 2 右手上举、左手下压
  {  8,  3, 21, 18, 12, 30, 22, 30 },   // 3 左手上举、右手下压
  {  6, 16, 26, 16, 10, 24, 22, 30 },   // 4 提左膝 + 双手前伸
  { 14, 17, 18, 17,  9, 30, 23, 30 },   // 5 双手抱胸 + 双腿分开
  {  5,  6, 27, 20,  8, 30, 24, 30 },   // 6 侧展臂 + 跨步
  { 10,  3, 22,  3, 13, 30, 19, 30 }    // 7 双拳上冲
};
const int8_t BOB_DANCE[8] PROGMEM = { 0, -1, 0, -1, 0, 1, -1, 0 };

// 按姿势画一帧火柴人；bob 只作用于头、躯干、手臂，脚始终踩地
// 注意：姿势表是 int8_t，取值必须强制转回有符号，否则 -1 会变成 255 画到屏外
void drawFigure(const int8_t* p, int bob) {
  memset(sprBuf, 0, sizeof(sprBuf));
  sDisc(16, 5 + bob, 2);                                     // 头
  sLine(16, 8 + bob, 16, 22 + bob);                          // 躯干
  sLine(16, 12 + bob, (int8_t)pgm_read_byte(p + 0), (int8_t)pgm_read_byte(p + 1) + bob);  // 左臂
  sLine(16, 12 + bob, (int8_t)pgm_read_byte(p + 2), (int8_t)pgm_read_byte(p + 3) + bob);  // 右臂
  sLine(16, 22 + bob, (int8_t)pgm_read_byte(p + 4), (int8_t)pgm_read_byte(p + 5));        // 左腿
  sLine(16, 22 + bob, (int8_t)pgm_read_byte(p + 6), (int8_t)pgm_read_byte(p + 7));        // 右腿
}

// 贴到屏幕 x=80~111，y=16~47（页 2~5）；dancing=true 走街舞，false 走待机
void oledDrawFigure(bool dancing, uint8_t f) {
  if (!oledReady) return;
  if (dancing) {
    f &= 0x07;
    drawFigure(POSE_DANCE[f], (int8_t)pgm_read_byte(&BOB_DANCE[f]));
  } else {
    f &= 0x03;
    drawFigure(POSE_IDLE[f], (int8_t)pgm_read_byte(&BOB_IDLE[f]));
  }
  for (uint8_t p = 0; p < 4; p++) oledWriteHalf(p + 2, 80, sprBuf[p], 32);
}

/* ---------------- 右半屏：音符跳动（8×8 画布内两枚八分音符） ----------------
 * 符头用实心圆点，符干竖线，符尾一小段斜线；两枚音符错开相位上下跳，
 * 有音乐时幅度大、节奏快，静音时小幅轻晃，看起来像随拍子起伏。
 * ---------------------------------------------------------------------- */
const uint8_t NOTE_LIFT[8]      PROGMEM = { 0, 1, 2, 3, 4, 3, 2, 1 };   // 跳动幅度
const uint8_t NOTE_LIFT_IDLE[4] PROGMEM = { 0, 1, 2, 1 };               // 待机轻晃

// 画一枚八分音符：符头圆心 (cx,cy)，符号朝右上
void drawNote(int cx, int cy) {
  sDisc(cx, cy, 2);                            // 符头
  sLine(cx + 2, cy - 1, cx + 2, cy - 8);       // 符干
  sLine(cx + 2, cy - 8, cx + 5, cy - 5);       // 符尾
}

void oledDrawNotes(bool dancing, uint8_t f) {
  if (!oledReady) return;
  memset(sprBuf, 0, sizeof(sprBuf));
  uint8_t l1, l2;
  if (dancing) {
    l1 = pgm_read_byte(&NOTE_LIFT[f & 0x07]);
    l2 = pgm_read_byte(&NOTE_LIFT[(f + 4) & 0x07]);   // 第二枚反相，像两个音交替起落
  } else {
    l1 = pgm_read_byte(&NOTE_LIFT_IDLE[f & 0x03]);
    l2 = pgm_read_byte(&NOTE_LIFT_IDLE[(f + 2) & 0x03]);
  }
  drawNote(8,  25 - l1);                       // 左音符（低一些）
  drawNote(19, 22 - (l2 * 2 / 3));             // 右音符（高一些，幅度略小）
  for (uint8_t p = 0; p < 4; p++) oledWriteHalf(p + 2, 80, sprBuf[p], 32);
}

// 统一入口：按 oledMode 决定画小人还是画音符
void oledDrawRight(bool dancing, uint8_t f) {
  if (oledMode) oledDrawNotes(dancing, f);
  else          oledDrawFigure(dancing, f);
}

/* ---------------- 氛围灯实现（三路软件 PWM） ---------------- */
// 三路亮度直接写进 lampNow[]，中断每 160us 扫一级，32 级扫完就是一次刷新
void lampSet(uint8_t r, uint8_t g, uint8_t b) {
  lampNow[0] = r; lampNow[1] = g; lampNow[2] = b;
}

// Timer2 溢出中断：16MHz / 8 / 256 = 7812Hz，每溢出一次推进一级，
// 32 级扫完一次 = 244Hz 刷新率，肉眼看不到闪。
// 用 OVF 而不是 COMPA，是为了避开 Arduino 核心 Tone 库占用的 TIMER2_COMPA。
// 每一级里，亮度大于当前级的通道点亮（共阳是拉低亮），小于的熄灭
ISR(TIMER2_OVF_vect) {
  static uint8_t ph = 0;
  uint8_t r = lampNow[0] >> 3;      // 0~255 折成 0~31 级
  uint8_t g = lampNow[1] >> 3;
  uint8_t b = lampNow[2] >> 3;
  if (RGB_ANODE) {                  // 共阳：低电平点亮
    if (ph < r) PORTC &= ~(1 << PC0); else PORTC |= (1 << PC0);
    if (ph < g) PORTC &= ~(1 << PC1); else PORTC |= (1 << PC1);
    if (ph < b) PORTC &= ~(1 << PC2); else PORTC |= (1 << PC2);
  } else {                          // 共阴：高电平点亮
    if (ph < r) PORTC |= (1 << PC0); else PORTC &= ~(1 << PC0);
    if (ph < g) PORTC |= (1 << PC1); else PORTC &= ~(1 << PC1);
    if (ph < b) PORTC |= (1 << PC2); else PORTC &= ~(1 << PC2);
  }
  ph = (ph + 1) & 0x1F;
}

void lampInit() {
  pinMode(PIN_R, OUTPUT);
  pinMode(PIN_G, OUTPUT);
  pinMode(PIN_B, OUTPUT);
  // 先按"全灭"把三个脚摆到位：共阳要高、共阴要低
  if (RGB_ANODE) PORTC |= (1 << PC0) | (1 << PC1) | (1 << PC2);
  else           PORTC &= ~((1 << PC0) | (1 << PC1) | (1 << PC2));
  lampSet(0, 0, 0);

  TCCR2A = 0;                       // 普通模式
  TCCR2B = (1 << CS21);             // 预分频 8
  TCNT2  = 0;
  TIFR2  = (1 << TOV2);
  TIMSK2 = (1 << TOIE2);
}

// 灯珠自检：红→绿→蓝→白→灭，用来判断是"没接线"还是"固件没烧进去"
// 关键用法：只要这五步有反应，就说明灯的接法（共阳/共阴）是对的
void lampSelfTest() {
  const uint8_t c[5][3] = { {255,0,0}, {0,255,0}, {0,0,255}, {200,200,200}, {0,0,0} };
  for (uint8_t i = 0; i < 5; i++) {
    lampSet(c[i][0], c[i][1], c[i][2]);
    delay(260);
  }
  lampDirty = true;
  lampMs = 0;
}

// HSV → RGB（只用到 S=255、V 可变，省掉一部分乘法）
void hsv2rgb(uint8_t h, uint8_t v, uint8_t* rp, uint8_t* gp, uint8_t* bp) {
  uint8_t region = h / 43;
  uint8_t rem    = (uint8_t)((h - region * 43) * 6);
  uint8_t q = (uint16_t)v * (255 - rem) / 255;
  uint8_t t = (uint16_t)v * rem / 255;
  switch (region) {
    case 0:  *rp = v; *gp = t; *bp = 0; break;
    case 1:  *rp = q; *gp = v; *bp = 0; break;
    case 2:  *rp = 0; *gp = v; *bp = t; break;
    case 3:  *rp = 0; *gp = q; *bp = v; break;
    case 4:  *rp = t; *gp = 0; *bp = v; break;
    default: *rp = v; *gp = 0; *bp = q; break;
  }
}

/* ---------------- 红外 NEC 解码（引脚中断，D11=PB3=PCINT3） ----------------
 * 下降沿到下降沿的间隔判断：
 *   间隔 >8ms  → 引导头（重新计位）
 *   1.9~2.7ms  → 数据 1；0.8~1.5ms → 数据 0；其它丢弃
 * ------------------------------------------------------------------ */
volatile uint32_t irFallUs   = 0;
volatile uint32_t irBits     = 0;
volatile uint8_t  irBitN     = 0;
volatile bool     irActive   = false;
volatile uint8_t  irAddrGet  = 0;
volatile uint8_t  irCmdGet   = 0;
volatile bool     irHaveNew  = false;
volatile uint16_t irFrameCnt = 0;

ISR(PCINT0_vect) {
  if (PINB & (1 << 3)) return;            // 上升沿，不关心
  uint32_t now = micros();
  uint32_t dt  = now - irFallUs;
  irFallUs = now;

  if (dt > 8000) { irBits = 0; irBitN = 0; irActive = true; return; }
  if (!irActive) return;

  bool b;
  if      (dt > 1900 && dt < 2700) b = true;
  else if (dt > 800  && dt < 1500) b = false;
  else { irActive = false; return; }

  if (b) irBits |= ((uint32_t)1 << irBitN);
  irBitN++;

  if (irBitN == 32) {
    irAddrGet = (uint8_t)(irBits & 0xFF);
    irCmdGet  = (uint8_t)((irBits >> 16) & 0xFF);
    irFrameCnt++;
    irHaveNew = true;
    irActive  = false;
    irBits    = 0;
    irBitN    = 0;
  }
}

/* ---------------- 红外键位表（实测码值，放 Flash） ----------------
 * 1~9 对应打击板 16 键表的前 9 个索引（0~8）；OK = 播放/暂停
 * 若现场实测顺序与下表不符，按下对应键后看串口 IR,CMD=0xXX，改这里即可
 */
const uint8_t IR_DIGIT[9] PROGMEM = {
  0x45, 0x46, 0x47,   // 1 2 3
  0x44, 0x40, 0x43,   // 4 5 6
  0x07, 0x15, 0x09    // 7 8 9
};
const uint8_t IR_OK = 0x1C;

uint8_t irLastCmd = 0;         // 最近收到的命令码（OLED 显示用）
bool    irSeen    = false;

// 命令码 → 打击板索引（0~8）；找不到返回 0xFF
uint8_t irDigitIndex(uint8_t cmd) {
  for (uint8_t i = 0; i < 9; i++)
    if (pgm_read_byte(&IR_DIGIT[i]) == cmd) return i;
  return 0xFF;
}

/* ---------------- 旋律缓冲区（紧凑存储，省 SRAM） ----------------
 * 每音：索引 1 字节（0~15，0xFF=休止）+ 时长 1 字节（×50ms）
 * */
const uint8_t MAX_NOTES = 34;
uint8_t noteIdx[MAX_NOTES];
uint8_t noteDur50[MAX_NOTES];
uint8_t noteCount = 0;

// ---------------- 旋律播放状态机 ----------------
bool     playing = false;
int      curNote = 0;
unsigned long noteStart = 0;
bool     noteOn = false;

// ---------------- 已播放时长（只在真正播放时累加） ----------------
uint32_t playAccMs = 0;         // 累计播放毫秒，中断/暂停的时间不算
unsigned long accMark = 0;      // 上次累加到哪儿了

void playTimeTick() {
  unsigned long now = millis();
  if (playing) playAccMs += now - accMark;   // 暂停时不加，续播接着累加
  accMark = now;
}

// ---------------- 按键板单音（BEEP） ----------------
bool     beepOn = false;
int      beepFreq = 0;
unsigned long beepStart = 0;
unsigned long beepDur = 0;

char     showKey[4] = "--";     // OLED 当前按键名
unsigned long danceMs = 0;      // 小人换帧计时
uint8_t  danceFrame = 0;        // 小人当前帧
bool     animDancing = false;   // false=待机休息，true=跳街舞
unsigned long danceUntil = 0;   // 跳到这里的时间点为止（按一次键跳 DANCE_HOLD 毫秒）

const uint16_t DANCE_HOLD = 2000;   // 每按一次键，小人至少跳 2 秒

// 主循环里定时调用：负责换色、呼吸、刷新三路亮度
void lampTick() {
  if (!lampOn) {
    if (lampDirty) { lampSet(0, 0, 0); lampDirty = false; }   // 关灯：三路全灭
    return;
  }
  bool active = playing || beepOn || ((long)(danceUntil - millis()) > 0);
  unsigned long now = millis();
  uint16_t interval = active ? 40 : 90;                      // 演奏时刷新快一点
  if (!lampDirty && now - lampMs < interval) return;
  lampMs = now;
  lampDirty = false;

  if (lampHit) {                       // 起音：色相跟音高走，亮度打满
    lampHit = false;
    uint8_t idx = freqToIndex(showFreq);
    lampHue = (idx == 0xFF) ? (uint8_t)(lampHue + 27) : (uint8_t)(idx * 16);
    lampLevel = LAMP_MAX;
  } else if (lampLevel > 12) {
    lampLevel -= active ? 6 : 3;       // 音与音之间亮度回落，像跟着节拍呼吸
  } else {
    lampLevel = 8 + (uint8_t)((millis() / 120) & 0x07);   // 静音：8~15 轻微起伏
    if (!active) lampHue += 1;                            // 静音时色相慢慢流转
  }

  uint8_t r, g, b;
  hsv2rgb(lampHue, lampLevel, &r, &g, &b);
  lampSet(r, g, b);
}


// 触发/延长跳舞：正在放旋律时由 playing 决定，单音按键靠这个计时兜住
void kickDance(uint16_t ms) {
  unsigned long t = millis() + ms;
  if ((long)(t - danceUntil) > 0) danceUntil = t;
}

// ---------------- 键盘消抖 ----------------
int      lastKey = -1;
unsigned long lastKeyMs = 0;

// ---------------- 串口 ----------------
unsigned long hb = 0;
char serialBuf[18];
int  serialLen = 0;

int freeMem() {
  extern int __heap_start;
  extern int *__brkval;
  int v;
  return (int)&v - (__brkval ? (int)__brkval : (int)&__heap_start);
}

/* ---------------- OLED 刷新 ---------------- */
void updateOLED() {
  if (!oledReady) return;

  uint32_t secs = playAccMs / 1000;      // 已播放秒数

  static bool lastPlaying = false;
  static int  lastFreq = -1;
  static int  lastCount = -1;
  static char lastKey[4] = "";
  static uint32_t lastSec = 0xFFFFFFFF;

  if (playing == lastPlaying && showFreq == lastFreq && (int)noteCount == lastCount &&
      !strcmp(showKey, lastKey) && secs == lastSec) return;

  lastPlaying = playing; lastFreq = showFreq; lastCount = (int)noteCount;
  strcpy(lastKey, showKey); lastSec = secs;

  char tmp[24];

  snprintf(tmp, sizeof(tmp), "M:%s", playing ? "PLAY" : "STOP");
  oledTextLeft(0, tmp);                      // 第 1 行

  if (showFreq > 0) snprintf(tmp, sizeof(tmp), "N:%dHz", showFreq);
  else              strcpy(tmp, "N:--");
  oledTextLeft(2, tmp);                      // 第 2 行

  snprintf(tmp, sizeof(tmp), "K:%s", showKey);
  oledTextLeft(4, tmp);                      // 第 3 行

  // 第 4 行改成已播放时长 MM:SS，超过 99 分钟按 99:59 封顶
  uint32_t mm = secs / 60;
  uint32_t ss = secs % 60;
  if (mm > 99) { mm = 99; ss = 59; }
  snprintf(tmp, sizeof(tmp), "T:%02lu:%02lu", (unsigned long)mm, (unsigned long)ss);
  oledTextLeft(6, tmp);
}

void setup() {
  Serial.begin(115200);
  randomSeed(micros());

  pinMode(BUZZER, OUTPUT);
  buzSilence();

  // 氛围灯：三路 RGB 引脚 + 软件 PWM 中断
  // （注意：之前 v4.2 按 WS2812 单总线写的固件，遇到 V/R/G/B 这种四脚灯永远点不亮）
  lampInit();

  // 键盘：行输出，列内部上拉输入
  for (int i = 0; i < 4; i++) {
    pinMode(pgm_read_byte(&ROWS[i]), OUTPUT);
    digitalWrite(pgm_read_byte(&ROWS[i]), HIGH);
    pinMode(pgm_read_byte(&COLS[i]), INPUT_PULLUP);
  }

  // 红外：D11 上拉输入 + 引脚变化中断（只开 PCINT3）
  pinMode(IR_PIN, INPUT_PULLUP);
  irFallUs = micros();
  PCMSK0 = (1 << PCINT3);
  PCIFR  = (1 << PCIF0);
  PCICR |= (1 << PCIE0);

  // I2C 总线卡死恢复：A5 拨 9 个时钟松开 SDA
  pinMode(A5, OUTPUT);
  pinMode(A4, INPUT_PULLUP);
  for (int i = 0; i < 9; i++) {
    digitalWrite(A5, HIGH); delayMicroseconds(5);
    digitalWrite(A5, LOW);  delayMicroseconds(5);
  }
  Wire.begin();
  Wire.setClock(400000);
  delay(30);

  Serial.print("Free RAM=");
  Serial.println(freeMem());

  oledInit();
  Serial.print("OLED ready=");
  Serial.println(oledReady);
  Serial.print("OLED addr=0x");
  Serial.println(oledAddr, HEX);
  Serial.print("Free RAM after OLED=");
  Serial.println(freeMem());

  if (oledReady) {
    oledTextLeft(0, "MusicBox");
    oledTextLeft(2, "IR on D11");
    oledTextLeft(4, "Ready...");
    oledDrawRight(false, 0);       // 开局先画一张待机画面
    delay(5);
  }

  // 氛围灯与 OLED 无关，OLED 挂了也要跑一遍自检
  lampSelfTest();                  // 开机自检：红→绿→蓝→白→灭，确认灯与接法正常
  lampTick();                      // 再亮一帧暖色微光

  Serial.println("MusicBox v4.3 Start");
  if (!oledReady) { buzTone(660); delay(200); buzSilence(); }   // OLED 没起来，用声音提示
}

/* ---------------- 红外帧处理（动作不放在中断里） ---------------- */
void irTick() {
  bool has;
  noInterrupts();
  has = irHaveNew;
  uint8_t cmd = irCmdGet;
  irHaveNew = false;
  interrupts();
  if (!has) return;
  if (cmd == 0xFF) return;

  irLastCmd = cmd;
  irSeen = true;
  Serial.print("IR,CMD=0x");
  if (cmd < 0x10) Serial.print('0');
  Serial.println(cmd, HEX);

  // OK 键：播放 / 暂停 切换
  if (cmd == IR_OK) {
    Serial.println("IR,ACT=PLAY");
    if (playing)             { stopAll(); }
    else if (noteCount == 0) { Serial.println("IR,WARN,NO_NOTES"); startBeep(660, 90, "--"); }
    else                     { startPlay(); }
    return;
  }

  // 1~9 键：对应打击板前 9 个音
  uint8_t idx = irDigitIndex(cmd);
  if (idx == 0xFF) return;                    // 未绑定的键（* 0 # 方向键）只打印码值
  uint16_t f = indexFreq(idx);
  char nm[4];
  strcpy_P(nm, (const char*)&KEY_NAME[idx >> 2][idx & 3]);
  Serial.print("KEY,"); Serial.println(f);    // 回传物理按键，供网页录音录入
  startBeep(f, 180, nm);
}

void loop() {
  if (beepOn && millis() - beepStart >= beepDur) {
    buzSilence();
    beepOn = false;
  }

  scanKeypad();
  playTick();
  playTimeTick();          // 累计"已播放时长"，OLED 第 4 行显示
  parseSerial();
  irTick();

  if (millis() - oledMs >= 500) {
    oledMs = millis();
    updateOLED();
  }

  // 小人动画：发声时跳街舞（130ms/帧），按键后继续跳满 DANCE_HOLD，之后待机（650ms/帧）
  bool dancing  = playing || beepOn || ((long)(danceUntil - millis()) > 0);
  uint16_t step = oledMode ? (dancing ? 110 : 420)      // 音符：跳得更勤快
                           : (dancing ? 130 : 650);     // 小人：街舞 130ms / 待机 650ms
  if (dancing != animDancing) {                 // 状态切换立刻重绘，避免卡在旧姿势
    animDancing = dancing;
    danceFrame  = 0;
    danceMs     = millis() - step;
  }
  if (millis() - danceMs >= step) {
    danceMs = millis();
    danceFrame = (uint8_t)((danceFrame + 1) & 0x07);
    oledDrawRight(animDancing, danceFrame);
  }

  lampTick();

  if (millis() - hb >= 2000) {
    hb = millis();
    Serial.print("ALIVE ");
    Serial.println(millis() / 1000);
  }
}

/* ---------------- 4×4 矩阵键盘扫描 ---------------- */
int scanKeypad() {
  for (int r = 0; r < 4; r++) {
    for (int k = 0; k < 4; k++) digitalWrite(pgm_read_byte(&ROWS[k]), HIGH);
    digitalWrite(pgm_read_byte(&ROWS[r]), LOW);
    for (int c = 0; c < 4; c++) {
      if (digitalRead(pgm_read_byte(&COLS[c])) == LOW) {
        int key = r * 4 + c;
        if (key != lastKey && millis() - lastKeyMs > 20) {
          uint16_t f = pgm_read_word(&KEY_FREQ[r][c]);
          char nm[4];
          strcpy_P(nm, (const char*)&KEY_NAME[r][c]);
          startBeep(f, 180, nm);
          Serial.print("KEY,"); Serial.println(f);
          lastKey = key;
          lastKeyMs = millis();
        }
        return key;
      }
    }
  }
  lastKey = -1;
  return -1;
}

/* ---------------- 旋律播放控制 ----------------
 * 中断与续播：STOP（网页按钮或遥控 OK）只让播放停下来，并把当前音记进 resumeNote；
 * 再按一次 OK 就从 resumeNote 接着放，不从头重来。
 * 只有换曲（CLEAR 后重新灌谱）或整首放完，才把续播点清零。
 * ------------------------------------------------------------------ */
uint8_t resumeNote = 0;        // 中断点：下一次 PLAY 从这个音接着放

void startPlay() {
  if (noteCount == 0) return;
  playing = false;
  noteOn  = false;
  beepOn  = false;
  buzSilence();
  // 有中断点在有效范围内就接着放，否则（新曲 / 已放完）从头开始
  curNote = (resumeNote > 0 && resumeNote < noteCount) ? resumeNote : 0;
  playing = true;
  Serial.print("STATE,PLAY,");
  Serial.println(curNote);           // 带上起始音序号，网页可显示"从第 N 音继续"
}
void stopPlay() {
  bool wasPlaying = playing;
  if (wasPlaying) resumeNote = curNote;   // 记下听到哪儿了，供下次继续
  playing = false;
  noteOn  = false;
  buzSilence();
  if (wasPlaying) kickDance(500);   // 曲子放完/被打断，再收个尾动作，不硬切回待机
}
void stopAll() {
  stopPlay();
  beepOn = false;
  buzSilence();
  showFreq = 0;
  strcpy(showKey, "--");
  Serial.println("STATE,STOP");
}

/* ---------------- 旋律非阻塞节拍 ---------------- */
void playTick() {
  if (!playing) return;
  if (!noteOn) {
    int16_t freq = indexFreq(noteIdx[curNote]);
    showFreq = freq;
    lampHit = true;                       // 氛围灯跟着这一音换色
    if (freq > 0) buzTone(freq);
    else          buzSilence();
    noteStart = millis();
    noteOn = true;
    Serial.print("NOTE,"); Serial.println(curNote);
  } else if (millis() - noteStart >= (uint32_t)noteDur50[curNote] * 50) {
    buzSilence();
    curNote++;
    noteOn = false;
    if (curNote >= noteCount) stopPlay();
  }
}

/* ---------------- 按键板单音 ---------------- */
void startBeep(int freq, int dur, const char* keyName) {
  stopPlay();
  beepFreq = freq;
  beepDur  = dur;
  showFreq = freq;
  // 键盘 / 遥控器按下来时自带音名；网页发的 BEEP 命令只有频率，这里反查音名，
  // 否则 OLED 的 K 行会空成 "--"
  if (keyName && keyName[0]) {
    strcpy(showKey, keyName);
  } else {
    uint8_t idx = freqToIndex((uint16_t)freq);
    if (idx == 0xFF) strcpy(showKey, "--");
    else             strcpy_P(showKey, (const char*)&KEY_NAME[idx >> 2][idx & 3]);
  }
  buzTone(beepFreq);
  lampHit = true;                     // 敲一下打击板，灯也亮一下
  beepStart = millis();
  beepOn = true;
  kickDance(DANCE_HOLD);          // 按一次键，小人跳满 2 秒再回待机
}

/* ---------------- 串口解析 ---------------- */
void parseSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLen > 0) {
        serialBuf[serialLen] = 0;
        handleLine(serialBuf);
        serialLen = 0;
      }
    } else if (serialLen < 17) {
      serialBuf[serialLen++] = c;
    }
  }
}
void handleLine(char* line) {
  char* cmd = line;
  char* arg = strchr(line, ',');
  if (arg) { *arg = 0; arg++; }

  if (!strcmp(cmd, "CLEAR")) {
    noteCount  = 0;
    resumeNote = 0;                // 换曲了，续播点作废
    playAccMs  = 0;                // 换曲，已播放时长归零
    accMark    = millis();
    stopAll();
  } else if (!strcmp(cmd, "NOTE")) {
    char* p = strchr(arg ? arg : "", ',');
    if (!p) return;
    *p = 0;
    int f = atoi(arg);
    int d = atoi(p + 1);
    if (noteCount < MAX_NOTES) {
      noteIdx[noteCount]   = freqToIndex((uint16_t)f);
      noteDur50[noteCount] = constrain(d / 50, 0, 255);
      noteCount++;
    }
  } else if (!strcmp(cmd, "END")) {
    // 乐谱接收完成
  } else if (!strcmp(cmd, "PLAY")) {
    startPlay();
  } else if (!strcmp(cmd, "STOP")) {
    stopAll();
  } else if (!strcmp(cmd, "BEEP")) {
    char* p = strchr(arg ? arg : "", ',');
    if (!p) return;
    *p = 0;
    startBeep(atoi(arg), atoi(p + 1), "");
  } else if (!strcmp(cmd, "LED")) {
    if (arg && (arg[0] == 'T' || arg[0] == 't')) {      // LED,T = 灯珠自检
      Serial.println("LED,T");
      lampSelfTest();
      return;
    }
    lampOn = !(arg && atoi(arg) == 0);
    lampDirty = true;                            // 下一拍立刻刷成开/关
    lampTick();
    Serial.print("LED,");
    Serial.println(lampOn ? 1 : 0);
  } else if (!strcmp(cmd, "FIG")) {
    int m = atoi(arg ? arg : "0");
    oledMode = (m == 1) ? 1 : 0;                 // 0=跳舞小人 1=音符跳动
    danceFrame = 0;
    danceMs = millis() - 5000;                   // 立刻按新模式重绘
    Serial.print("FIG,");
    Serial.println(oledMode);                    // 回执，网页据此点亮当前选项
  } else if (!strcmp(cmd, "VER")) {
    Serial.println("VER,4.3");                // 网页用它判断板子固件是否带音量功能
  } else if (!strcmp(cmd, "VOL")) {
    int v = atoi(arg ? arg : "0");
    buzSetVolume((uint8_t)constrain(v, 0, 100));
    Serial.print("VOL,");
    Serial.println(volume);                 // 回执，网页可据此同步滑块
  }
}
