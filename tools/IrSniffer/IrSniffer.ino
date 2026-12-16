/* ============================================================
 *  红外遥控抓码器（NEC 协议，免库自写解码）
 *  用途：按下遥控器每个键，把串口打印的 地址 + 命令 HEX 记下来
 *  接线：接收头 OUT → A0，VCC → 5V，GND → GND
 *  串口：115200 8N1
 *
 *  NEC 时序（接收头输出为负逻辑，有信号时为低电平）：
 *    引导：9ms 低 + 4.5ms 高
 *    数据位：562us 低 + 562us 高 = 0；562us 低 + 1687us 高 = 1
 *    32 位，低位先发：地址(8) + 地址反码(8) + 命令(8) + 命令反码(8)
 *    连发帧：9ms 低 + 2.25ms 高（按住不放时出现）
 *
 *  输出示例：
 *    NEC ADDR=0x00 CMD=0x45 ~CMD=0xBA RAW=0x00FF45BB
 *  → 记下每个键的 CMD 值发给我，我来做动作映射
 * ============================================================ */

const uint8_t IR_PIN = A0;   // 红外接收头 OUT 接 A0（板上唯一空脚区）

// 已抓到的键值表（最多记 20 个，方便你去重）
uint8_t  keyCmd[20];
uint8_t  keyCnt = 0;

// 读取一帧 NEC；成功返回 true
bool readNEC(uint32_t &code, bool &isRepeat) {
  isRepeat = false;

  // 引导 mark：等一个低电平，长度应在 9ms 左右
  uint32_t lead = pulseIn(IR_PIN, LOW, 40000);
  if (lead == 0) return false;                 // 40ms 内没信号，直接返回
  if (lead < 6000 || lead > 13000) {           // 不像 NEC 引导
    Serial.print("[非NEC引导] 低="); Serial.print(lead); Serial.println("us");
    return false;
  }

  // 引导 space：4.5ms=新帧，2.25ms=连发帧
  uint32_t gap = pulseIn(IR_PIN, HIGH, 12000);
  if (gap > 1500 && gap < 3400) { isRepeat = true; return true; }
  if (gap < 250 || gap > 1300) {
    Serial.print("[引导间隔异常] 高="); Serial.print(gap); Serial.println("us");
    return false;
  }

  // 32 位数据
  uint32_t v = 0;
  for (uint8_t i = 0; i < 32; i++) {
    uint32_t m = pulseIn(IR_PIN, LOW, 2500);   // 位 mark ≈ 562us
    if (m < 180 || m > 1100) {
      Serial.print("[位mark异常] i="); Serial.print(i);
      Serial.print(" 时长="); Serial.println(m);
      return false;
    }
    uint32_t s = pulseIn(IR_PIN, HIGH, 4000);  // 位 space：562=0，1687=1
    if (s < 180 || s > 3200) {
      Serial.print("[位space异常] i="); Serial.print(i);
      Serial.print(" 时长="); Serial.println(s);
      return false;
    }
    v >>= 1;                                   // 低位先到：右移后填最高位
    if (s > 1000) v |= 0x80000000UL;           // 长间隔 = 1
  }
  code = v;
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(IR_PIN, INPUT_PULLUP);   // 接收头空闲输出高电平
  delay(300);
  Serial.println("\n=== 红外抓码器（NEC）===");
  Serial.println("接线：OUT→A0  VCC→5V  GND→GND");
  Serial.println("请对准接收头，逐个按键，每次按键间隔 0.5 秒以上");
  Serial.println("--------------------------------------");
}

void loop() {
  uint32_t code = 0;
  bool rep = false;
  if (!readNEC(code, rep)) return;

  if (rep) {                       // 连发帧：按住不放时不断出现，不重复打印
    return;
  }

  uint8_t addr  = (code      ) & 0xFF;
  uint8_t addrN = (code >>  8) & 0xFF;
  uint8_t cmd   = (code >> 16) & 0xFF;
  uint8_t cmdN  = (code >> 24) & 0xFF;

  // 校验反码，判断解码是否可信
  bool ok = ((uint8_t)(addr ^ addrN) == 0xFF) && ((uint8_t)(cmd ^ cmdN) == 0xFF);

  Serial.print(ok ? "NEC " : "NEC?(反码不符) ");
  Serial.print("ADDR=0x");
  if (addr < 0x10) Serial.print('0');
  Serial.print(addr, HEX);
  Serial.print(" CMD=0x");
  if (cmd < 0x10) Serial.print('0');
  Serial.print(cmd, HEX);
  Serial.print(" ~CMD=0x");
  if (cmdN < 0x10) Serial.print('0');
  Serial.print(cmdN, HEX);
  Serial.print(" RAW=0x");
  Serial.println(code, HEX);

  // 记录新出现的键，方便统计一共抓到几个
  bool found = false;
  for (uint8_t i = 0; i < keyCnt; i++) if (keyCmd[i] == cmd) found = true;
  if (!found && keyCnt < 20) {
    keyCmd[keyCnt++] = cmd;
    Serial.print("  → 第 ");
    Serial.print(keyCnt);
    Serial.print(" 个键，CMD=0x");
    if (cmd < 0x10) Serial.print('0');
    Serial.println(cmd, HEX);
  }

  delay(250);   // 防止同一次按键被重复打印
}