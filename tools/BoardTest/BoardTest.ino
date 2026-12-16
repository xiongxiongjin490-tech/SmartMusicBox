/* ============================================================
 *  板级自检程序（无外部库，便于编译上传）
 *  同时检测三件事：
 *    1. 板载 L 灯（D13）每秒闪烁 → 单片机是否在运行
 *    2. 蜂鸣器（D5）每秒滴一声 880Hz → 蜂鸣器接线/好坏
 *    3. 串口每秒打印 ALIVE 心跳，并回显收到的字符
 *  串口监视器波特率：115200 8N1
 * ============================================================ */

const int BUZZER = 5;          // 蜂鸣器信号脚，接 D5；另一端接 GND
const long PERIOD = 1000;      // 每秒一次
unsigned long last = 0;
bool ledState = false;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.println("Board Test Start");
}

void loop() {
  // 串口回显：监视器发什么就返回什么，用于验证双向通信
  while (Serial.available()) {
    Serial.write(Serial.read());
  }

  if (millis() - last >= PERIOD) {
    last = millis();

    // 1. L 灯翻转
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState ? HIGH : LOW);

    // 2. 蜂鸣器响 200ms
    tone(BUZZER, 880, 200);

    // 3. 串口心跳
    Serial.print("ALIVE ");
    Serial.print(millis() / 1000);
    Serial.println("s");
  }
}
