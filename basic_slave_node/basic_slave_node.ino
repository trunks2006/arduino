#include <LiquidCrystal.h>

/*
  从机节点 basic_slave_node

  角色：
  1. 在 Proteus 中连接所有外设：两块 LCD、传感器、三色 LED、菜单按键。
  2. 菜单按键只修改本地参数；按 OK 后从机把参数上报给主机。
  3. 主机收到菜单参数后，再发回正式 LED 控制帧。
  4. 从机只有收到 CRC 正确的主机控制帧，才执行 LED 点亮。

  这样设计的原因：
  - 提高要求 2 要体现“报文控制 LED”，所以不能按 OK 后从机直接点灯。
  - 提高要求 3 的菜单在 Proteus 端完成，因为实际主机只有 Mega2560 和 USB 线。
*/

const byte NODE_ID = 0x02;
const byte PEER_ID = 0x01;
const byte SOF_1 = 0x55;
const byte SOF_2 = 0xAA;
const byte MAX_PAYLOAD = 8;
const byte TYPE_CONTROL = 0x10;
const byte TYPE_MENU_REPORT = 0x20;
const byte TYPE_ACK = 0x80;

const byte MENU_LCD_RS_PH4 = 7;
const byte MENU_LCD_E_PH5 = 8;
const byte MENU_LCD_D4_PH6 = 9;
const byte MENU_LCD_D5_PB4 = 10;
const byte MENU_LCD_D6_PB5 = 11;
const byte MENU_LCD_D7_PB6 = 12;

const byte COMM_LCD_RS_PL0 = 49;
const byte COMM_LCD_E_PL1 = 48;
const byte COMM_LCD_D4_PL2 = 47;
const byte COMM_LCD_D5_PL3 = 46;
const byte COMM_LCD_D6_PL4 = 45;
const byte COMM_LCD_D7_PL5 = 44;

const byte POT_PF0_ADC0 = A0;
const byte LM35_PF1_ADC1 = A1;

const byte LED_RED_PA0 = 22;
const byte LED_GREEN_PA1 = 23;
const byte LED_BLUE_PA2 = 24;
const byte KEY_MODE_PA3 = 25;
const byte KEY_UP_PA4 = 26;
const byte KEY_DOWN_PA5 = 27;
const byte KEY_OK_PA6 = 28;

const unsigned long SENSOR_PERIOD_MS = 500;
const unsigned long LCD_PERIOD_MS = 300;
const unsigned long MENU_ACK_TIMEOUT_MS = 700;
const unsigned long KEY_DEBOUNCE_MS = 30;
const byte MAX_RETRIES = 2;

/*
  串口业务帧。
  真正在串口上传输时，前面还有 55 AA 帧头，后面还有 crcLo/crcHi。
*/
struct Frame {
  byte dst;
  byte src;
  byte seq;
  byte type;
  byte len;
  byte payload[MAX_PAYLOAD];
};

/*
  从机也会主动发送菜单上报帧，所以它同样需要等待主机 ACK。
  MENU_TX_IDLE     : 没有等待 ACK 的菜单上报帧。
  MENU_TX_WAIT_ACK : 菜单上报帧已发出，正在等主机确认。
*/
enum MenuTxState {
  MENU_TX_IDLE,
  MENU_TX_WAIT_ACK
};

LiquidCrystal menuLcd(MENU_LCD_RS_PH4, MENU_LCD_E_PH5, MENU_LCD_D4_PH6, MENU_LCD_D5_PB4, MENU_LCD_D6_PB5, MENU_LCD_D7_PB6);
LiquidCrystal commLcd(COMM_LCD_RS_PL0, COMM_LCD_E_PL1, COMM_LCD_D4_PL2, COMM_LCD_D5_PL3, COMM_LCD_D6_PL4, COMM_LCD_D7_PL5);

const byte LED_PINS[3] = {LED_RED_PA0, LED_GREEN_PA1, LED_BLUE_PA2};
const byte KEY_PINS[4] = {KEY_MODE_PA3, KEY_UP_PA4, KEY_DOWN_PA5, KEY_OK_PA6};
const char COLOR_NAMES[3] = {'R', 'G', 'B'};

MenuTxState menuTxState = MENU_TX_IDLE;
Frame pendingMenuFrame;
byte nextSeq = 1;
byte menuRetryCount = 0;
byte menuItem = 0;
byte menuColorStart = 0;
byte menuLedCount = 1;
byte menuDurationSec = 3;
byte activeColorStart = 0;
byte activeLedCount = 0;
byte activeDurationSec = 0;
byte lastSeq = 0;
byte keyStable[4];
byte keyLastRaw[4];
unsigned long keyLastChangeAt[4];
unsigned long lastSensorAt = 0;
unsigned long lastLcdAt = 0;
unsigned long lastMenuSendAt = 0;
unsigned long ledOffAt = 0;
unsigned long rxFrameCount = 0;
unsigned long ackSentCount = 0;
unsigned long menuAckCount = 0;
unsigned long crcErrorCount = 0;
int potPercent = 0;
float temperatureC = 0.0;
bool ledActive = false;
char statusText[7] = "WAIT";

byte clampByte(byte value, byte low, byte high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

void setStatus(const char *text) {
  snprintf(statusText, sizeof(statusText), "%s", text);
}

/*
  Modbus CRC16，与主机完全相同。

  重要点：
  - 初值是 0xFFFF。
  - 多项式反向形式是 0xA001。
  - CRC 不覆盖 55 AA 帧头。
  - CRC 覆盖 dst/src/seq/type/len/payload。

  如果主从任意一边改了算法、范围或字节序，通信 LCD 就会显示 CRC 错误，LED 不会执行。
*/
uint16_t modbusCrc16(const byte *data, byte length) {
  uint16_t crc = 0xFFFF;
  for (byte i = 0; i < length; i++) {
    crc ^= data[i];
    for (byte bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

/*
  把 Frame 转成参与 CRC 的连续字节。
  顺序必须与主机一致：dst src seq type len payload...
*/
void writeFrameBytes(const Frame &frame, byte *buffer) {
  buffer[0] = frame.dst;
  buffer[1] = frame.src;
  buffer[2] = frame.seq;
  buffer[3] = frame.type;
  buffer[4] = frame.len;
  for (byte i = 0; i < frame.len; i++) {
    buffer[5 + i] = frame.payload[i];
  }
}

/*
  发送完整串口帧。
  CRC 低字节先发，高字节后发，这是 Modbus CRC 的常见传输顺序。
*/
void sendFrame(const Frame &frame) {
  byte buffer[5 + MAX_PAYLOAD];
  writeFrameBytes(frame, buffer);
  uint16_t crc = modbusCrc16(buffer, 5 + frame.len);

  Serial.write(SOF_1);
  Serial.write(SOF_2);
  Serial.write(buffer, 5 + frame.len);
  Serial.write((byte)(crc & 0xFF));
  Serial.write((byte)(crc >> 8));
  Serial.flush();
}

/*
  收齐一帧后做 CRC 校验。

  校验通过：把 buffer 解析为 Frame，后续才允许执行业务。
  校验失败：crcErrorCount 增加，通信 LCD 显示 CRC，直接丢弃该帧。

  这就是“无差错接收”的核心：坏帧不能进入 LED 控制逻辑。
*/
bool fillFrameFromBuffer(const byte *buffer, byte payloadLen, Frame &frame) {
  uint16_t receivedCrc = buffer[5 + payloadLen] | ((uint16_t)buffer[6 + payloadLen] << 8);
  uint16_t calculatedCrc = modbusCrc16(buffer, 5 + payloadLen);
  if (receivedCrc != calculatedCrc) {
    crcErrorCount++;
    setStatus("CRC");
    return false;
  }

  frame.dst = buffer[0];
  frame.src = buffer[1];
  frame.seq = buffer[2];
  frame.type = buffer[3];
  frame.len = payloadLen;
  for (byte i = 0; i < payloadLen; i++) {
    frame.payload[i] = buffer[5 + i];
  }
  return true;
}

/*
  串口接收状态机。

  由于 Serial0 是字节流，接收端必须自己找帧头、读长度、等整帧收齐。
  len 字段决定 payload 长度，所以总长度为：5 个固定字段 + payloadLen + 2 个 CRC 字节。
*/
bool readFrame(Frame &frame) {
  static byte state = 0;
  static byte index = 0;
  static byte buffer[5 + MAX_PAYLOAD + 2];
  static byte expectedLen = 0;
  static byte totalLen = 0;

  while (Serial.available() > 0) {
    byte value = Serial.read();
    switch (state) {
      case 0:
        if (value == SOF_1) {
          state = 1;
        }
        break;
      case 1:
        state = (value == SOF_2) ? 2 : 0;
        index = 0;
        expectedLen = 0;
        totalLen = 0;
        break;
      case 2:
        buffer[index++] = value;
        if (index == 5) {
          expectedLen = buffer[4];
          if (expectedLen > MAX_PAYLOAD) {
            state = 0;
          } else {
            totalLen = 5 + expectedLen + 2;
            state = (index == totalLen) ? 4 : 3;
          }
        }
        break;
      case 3:
        buffer[index++] = value;
        if (index == totalLen) {
          state = 4;
        }
        break;
      case 4:
        state = 0;
        if (fillFrameFromBuffer(buffer, expectedLen, frame)) {
          return true;
        }
        return false;
    }

    if (state == 4) {
      state = 0;
      if (fillFrameFromBuffer(buffer, expectedLen, frame)) {
        return true;
      }
      return false;
    }
  }
  return false;
}

/*
  发送 ACK 帧。

  ACK payload 定义：
  payload[0] = 被确认帧 seq。
  payload[1] = 被确认帧 type。
  payload[2] = 状态，0 表示成功，1 表示失败。

  从机收到主机控制帧后，会用这个函数告诉主机“我已收到并处理”。
*/
void sendAck(byte seq, byte originalType, byte status) {
  Frame ack;
  ack.dst = PEER_ID;
  ack.src = NODE_ID;
  ack.seq = seq;
  ack.type = TYPE_ACK;
  ack.len = 3;
  ack.payload[0] = seq;
  ack.payload[1] = originalType;
  ack.payload[2] = status;
  sendFrame(ack);
  ackSentCount++;
}

/*
  根据当前 activeColorStart 和 activeLedCount 实际控制三色 LED。
  例如 colorStart=0、count=2 表示从 R 开始点亮 2 个，即 R 和 G。
*/
void setLedOutputs(bool enabled) {
  for (byte i = 0; i < 3; i++) {
    digitalWrite(LED_PINS[i], LOW);
  }
  if (!enabled) {
    return;
  }

  for (byte i = 0; i < activeLedCount; i++) {
    byte ledIndex = (activeColorStart + i) % 3;
    digitalWrite(LED_PINS[ledIndex], HIGH);
  }
}

/*
  真正执行 LED 控制命令。
  这个函数只在收到主机 TYPE_CONTROL 且 CRC 正确后调用。
*/
void startLedCommand(byte colorStart, byte count, byte durationSec) {
  activeColorStart = colorStart % 3;
  activeLedCount = clampByte(count, 1, 3);
  activeDurationSec = clampByte(durationSec, 1, 9);
  ledActive = true;
  ledOffAt = millis() + (unsigned long)activeDurationSec * 1000UL;
  setLedOutputs(true);
}

void updateLedTimer() {
  if (ledActive && (long)(millis() - ledOffAt) >= 0) {
    ledActive = false;
    activeLedCount = 0;
    setLedOutputs(false);
  }
}

/*
  构造菜单上报帧。
  从机按 OK 后发送 TYPE_MENU_REPORT 给主机，payload 保存当前菜单参数。
*/
void buildMenuFrame(Frame &frame) {
  frame.dst = PEER_ID;
  frame.src = NODE_ID;
  frame.seq = nextSeq++;
  frame.type = TYPE_MENU_REPORT;
  frame.len = 3;
  frame.payload[0] = menuColorStart;
  frame.payload[1] = menuLedCount;
  frame.payload[2] = menuDurationSec;
}

/*
  开始上报菜单参数，并进入等待主机 ACK 状态。
  如果主机没有 ACK，handleMenuSender 会负责重发。
*/
void startMenuReport() {
  buildMenuFrame(pendingMenuFrame);
  menuRetryCount = 0;
  menuTxState = MENU_TX_WAIT_ACK;
  lastMenuSendAt = millis();
  sendFrame(pendingMenuFrame);
  setStatus("SEND");
}

/*
  处理主机对菜单上报帧的 ACK。
  只有 seq、type、status 都匹配，才认为这次菜单上报成功。
*/
void handleMenuAck(const Frame &frame) {
  if (menuTxState != MENU_TX_WAIT_ACK || frame.len < 3) {
    return;
  }

  if (frame.payload[0] == pendingMenuFrame.seq && frame.payload[1] == pendingMenuFrame.type && frame.payload[2] == 0) {
    menuTxState = MENU_TX_IDLE;
    menuAckCount++;
    setStatus("MACK");
  }
}

/*
  菜单上报的超时重发逻辑。
  这和主机控制帧的 ACK 重传思路一致：等待、超时、重发、最终失败。
*/
void handleMenuSender() {
  if (menuTxState != MENU_TX_WAIT_ACK) {
    return;
  }

  unsigned long now = millis();
  if (now - lastMenuSendAt >= MENU_ACK_TIMEOUT_MS) {
    if (menuRetryCount < MAX_RETRIES) {
      menuRetryCount++;
      lastMenuSendAt = now;
      sendFrame(pendingMenuFrame);
    } else {
      menuTxState = MENU_TX_IDLE;
      setStatus("MFAIL");
    }
  }
}

/*
  处理主机发来的 LED 控制帧。

  readFrame 已经完成 CRC 校验，所以能进入这里的控制帧是合法帧。
  执行 LED 后立即回 ACK，主机收到 ACK 后就不会继续重发。
*/
void handleControlFrame(const Frame &frame) {
  rxFrameCount++;
  lastSeq = frame.seq;
  if (frame.len < 3) {
    sendAck(frame.seq, frame.type, 1);
    setStatus("BAD");
    return;
  }

  byte colorStart = frame.payload[0] % 3;
  byte count = clampByte(frame.payload[1], 1, 3);
  byte durationSec = clampByte(frame.payload[2], 1, 9);
  startLedCommand(colorStart, count, durationSec);
  sendAck(frame.seq, frame.type, 0);
  setStatus("RXOK");
}

/*
  从机收到一帧后的业务分发。
  dst/src 检查用于防止处理不是发给本节点的帧。
*/
void handleFrame(const Frame &frame) {
  if (frame.dst != NODE_ID || frame.src != PEER_ID) {
    return;
  }

  if (frame.type == TYPE_CONTROL) {
    handleControlFrame(frame);
  } else if (frame.type == TYPE_ACK) {
    handleMenuAck(frame);
  } else {
    sendAck(frame.seq, frame.type, 1);
    setStatus("BAD");
  }
}

/*
  按键检测。

  当前硬件接法是外部上拉 + 按下接地，代码也启用了 INPUT_PULLUP。
  因此按下时读到 LOW。
  KEY_DEBOUNCE_MS 用于消抖，避免一次按下被识别成多次。
*/
bool buttonPressed(byte index) {
  byte raw = digitalRead(KEY_PINS[index]);
  unsigned long now = millis();

  if (raw != keyLastRaw[index]) {
    keyLastRaw[index] = raw;
    keyLastChangeAt[index] = now;
  }

  if (now - keyLastChangeAt[index] >= KEY_DEBOUNCE_MS && raw != keyStable[index]) {
    keyStable[index] = raw;
    if (keyStable[index] == LOW) {
      return true;
    }
  }
  return false;
}

void changeCurrentMenuValue(int delta) {
  if (menuItem == 0) {
    menuColorStart = (menuColorStart + 3 + delta) % 3;
  } else if (menuItem == 1) {
    if (delta > 0) {
      menuLedCount = (menuLedCount >= 3) ? 1 : menuLedCount + 1;
    } else {
      menuLedCount = (menuLedCount <= 1) ? 3 : menuLedCount - 1;
    }
  } else {
    if (delta > 0) {
      menuDurationSec = (menuDurationSec >= 9) ? 1 : menuDurationSec + 1;
    } else {
      menuDurationSec = (menuDurationSec <= 1) ? 9 : menuDurationSec - 1;
    }
  }
}

/*
  菜单按键功能：
  MODE : 在颜色、数量、时间三个菜单项之间切换。
  UP   : 当前菜单项增加或循环。
  DOWN : 当前菜单项减少或循环。
  OK   : 把当前菜单参数上报给主机。
*/
void handleMenuButtons() {
  if (buttonPressed(0)) {
    menuItem = (menuItem + 1) % 3;
    setStatus("MENU");
  }
  if (buttonPressed(1)) {
    changeCurrentMenuValue(1);
    setStatus("SET");
  }
  if (buttonPressed(2)) {
    changeCurrentMenuValue(-1);
    setStatus("SET");
  }
  if (buttonPressed(3)) {
    startMenuReport();
  }
}

void updateSensors() {
  unsigned long now = millis();
  if (now - lastSensorAt < SENSOR_PERIOD_MS) {
    return;
  }

  lastSensorAt = now;
  potPercent = map(analogRead(POT_PF0_ADC0), 0, 1023, 0, 100);
  int lm35Raw = analogRead(LM35_PF1_ADC1);
  temperatureC = lm35Raw * (5.0 / 1023.0) * 100.0;
}

/*
  根据颜色起点和数量生成菜单上显示的颜色组合。
  例如：
  - R + N1 显示 R。
  - R + N2 显示 RG。
  - R + N3 显示 RGB。
*/
void buildColorCombo(char *combo) {
  byte count = clampByte(menuLedCount, 1, 3);
  for (byte i = 0; i < count; i++) {
    combo[i] = COLOR_NAMES[(menuColorStart + i) % 3];
  }
  combo[count] = '\0';
}

/*
  1602 LCD 一行 16 个字符。
  每次打印前补满空格，可以清掉上一次较长文本残留的字符。
*/
void printLine(LiquidCrystal &targetLcd, byte row, const char *text) {
  char out[17];
  byte i = 0;
  for (; i < 16 && text[i] != '\0'; i++) {
    out[i] = text[i];
  }
  for (; i < 16; i++) {
    out[i] = ' ';
  }
  out[16] = '\0';
  targetLcd.setCursor(0, row);
  targetLcd.print(out);
}

/*
  双 LCD 固定显示：
  - menuLcd 显示菜单参数，不翻页。
  - commLcd 显示通信状态、最近帧序号、ACK 数、传感器值和 CRC 错误数。
*/
void updateLcd() {
  unsigned long now = millis();
  if (now - lastLcdAt < LCD_PERIOD_MS) {
    return;
  }
  lastLcdAt = now;

  char line[17];
  char combo[4];
  buildColorCombo(combo);
  char selected = (menuItem == 0) ? 'C' : ((menuItem == 1) ? 'N' : 'T');
  snprintf(line, sizeof(line), ">%c %-3s N%u T%02u", selected, combo, menuLedCount, menuDurationSec);
  printLine(menuLcd, 0, line);
  snprintf(line, sizeof(line), "MODE UP DN OK");
  printLine(menuLcd, 1, line);

  snprintf(line, sizeof(line), "%-5s S%03u A%03lu", statusText, lastSeq, ackSentCount % 1000UL);
  printLine(commLcd, 0, line);
  snprintf(line, sizeof(line), "T%02d P%03d E%02lu", (int)(temperatureC + 0.5), potPercent, crcErrorCount % 100UL);
  printLine(commLcd, 1, line);
}

void setup() {
  Serial.begin(9600);

  for (byte i = 0; i < 3; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], LOW);
  }

  for (byte i = 0; i < 4; i++) {
    pinMode(KEY_PINS[i], INPUT_PULLUP);
    keyStable[i] = digitalRead(KEY_PINS[i]);
    keyLastRaw[i] = keyStable[i];
    keyLastChangeAt[i] = millis();
  }

  menuLcd.begin(16, 2);
  commLcd.begin(16, 2);
  menuLcd.clear();
  commLcd.clear();
  printLine(menuLcd, 0, "MENU LCD");
  printLine(menuLcd, 1, "MODE UP DN OK");
  printLine(commLcd, 0, "COMM LCD");
  printLine(commLcd, 1, "WAIT FRAME");
}

void loop() {
  Frame rxFrame;
  if (readFrame(rxFrame)) {
    handleFrame(rxFrame);
  }

  handleMenuButtons();
  handleMenuSender();
  updateSensors();
  updateLedTimer();
  updateLcd();
}