/*
  主机节点 basic_master_node

  角色：
  1. 通过 Serial0 和从机通信。
  2. 接收从机菜单上报的 LED 参数。
  3. 把这些参数重新封装成控制帧发给从机。
  4. 等待从机 ACK；如果超时则重发，重发仍失败则让 IO13/PB7 告警 LED 闪烁。

  正式串口帧格式：
  55 AA dst src seq type len payload... crcLo crcHi

  注意：
  - 55 AA 只是帧头，用来帮助接收端找到一帧的开始。
  - CRC 的计算范围不包含 55 AA，只包含 dst 到 payload 的内容。
  - CRC 采用 Modbus CRC16，低字节在前，高字节在后。
*/

const byte NODE_ID = 0x01;
const byte PEER_ID = 0x02;
const byte SOF_1 = 0x55;
const byte SOF_2 = 0xAA;
const byte MAX_PAYLOAD = 8;
const byte TYPE_CONTROL = 0x10;
const byte TYPE_MENU_REPORT = 0x20;
const byte TYPE_ACK = 0x80;
const byte ALARM_PB7 = 13;

const unsigned long SEND_PERIOD_MS = 5000;
const unsigned long ACK_TIMEOUT_MS = 700;
const unsigned long ALARM_BLINK_MS = 200;
const byte MAX_RETRIES = 2;

/*
  Frame 是去掉帧头和 CRC 后的“业务帧”。

  dst  : 目标节点 ID。主机发给从机时为 0x02。
  src  : 源节点 ID。主机发出的帧为 0x01。
  seq  : 帧序号，用来让 ACK 精确对应某一帧。
  type : 帧类型，例如控制帧、菜单上报帧、ACK 帧。
  len  : payload 的字节数。
  payload : 载荷数据。控制 LED 时保存颜色、数量、时间。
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
  主机发送控制帧后不能立刻认为成功，必须等待从机 ACK。
  TX_IDLE     : 当前没有等待确认的帧，可以发送新控制帧。
  TX_WAIT_ACK : 已经发出 pendingFrame，正在等对应 ACK。
*/
enum TxState {
  TX_IDLE,
  TX_WAIT_ACK
};

TxState txState = TX_IDLE;
Frame pendingFrame;
byte nextSeq = 1;
byte retryCount = 0;
byte ledColorStart = 0;
byte ledCount = 1;
byte ledDurationSec = 3;
bool alarmActive = false;
bool alarmLevel = false;
unsigned long lastSendAt = 0;
unsigned long lastCommandAt = 0;
unsigned long lastAlarmBlinkAt = 0;
unsigned long crcErrorCount = 0;
unsigned long menuReportCount = 0;

byte clampByte(byte value, byte low, byte high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

/*
  Modbus CRC16 计算函数。

  算法依据：
  - 初值 0xFFFF。
  - 每输入 1 个字节，先与 CRC 低 8 位异或。
  - 每个字节处理 8 次移位。
  - 如果最低位是 1，右移后再异或 0xA001。

  这里的 0xA001 是 Modbus CRC16 常用的反向多项式。
  主机和从机必须使用完全相同的计算范围和字节顺序，否则 CRC 一定对不上。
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
  把 Frame 中参与 CRC 的字段顺序写入 buffer。
  注意这里不写 55 AA，也不写 CRC 本身。
  buffer 内容正好是 CRC 的计算范围：dst src seq type len payload...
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
  发送一帧完整串口数据。

  发送顺序是：
  1. 帧头 55 AA。
  2. dst/src/seq/type/len/payload。
  3. CRC 低字节。
  4. CRC 高字节。

  Modbus CRC 通常低字节在前，因此这里先写 crc & 0xFF。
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
  接收端已经收齐 dst 到 crcHi 后，调用这个函数做最后校验。

  receivedCrc   : 帧尾带来的 CRC。
  calculatedCrc : 本机按同样范围重新算出的 CRC。

  只有两者相等，才把 buffer 解析成 Frame。
  如果 CRC 错误，说明帧内容在传输或解析中有问题，直接丢弃，不进入业务处理。
*/
bool fillFrameFromBuffer(const byte *buffer, byte payloadLen, Frame &frame) {
  uint16_t receivedCrc = buffer[5 + payloadLen] | ((uint16_t)buffer[6 + payloadLen] << 8);
  uint16_t calculatedCrc = modbusCrc16(buffer, 5 + payloadLen);
  if (receivedCrc != calculatedCrc) {
    crcErrorCount++;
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

  为什么要用状态机：串口是字节流，不会天然告诉我们“一帧从哪里开始、到哪里结束”。
  所以程序逐字节寻找 55 AA，然后根据 len 字段计算整帧总长度。

  state 0 : 等待 0x55。
  state 1 : 已收到 0x55，等待 0xAA。
  state 2 : 读取固定头 dst/src/seq/type/len。
  state 3 : 继续读取 payload 和 CRC。
  state 4 : 整帧收齐，做 CRC 校验并解析。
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

  ACK 的 payload 固定 3 字节：
  payload[0] = 被确认帧的 seq。
  payload[1] = 被确认帧的 type。
  payload[2] = 状态码，0 表示成功，1 表示错误。

  这样接收 ACK 的一方可以判断：
  - 这个 ACK 是不是确认我正在等待的那一帧。
  - 确认的是不是正确的帧类型。
  - 对方处理成功还是失败。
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
}

/*
  用当前菜单参数构造主机发给从机的 LED 控制帧。
  payload[0] : 颜色起点，0=R，1=G，2=B。
  payload[1] : 点亮数量，1 到 3。
  payload[2] : 点亮时间，1 到 9 秒。
*/
void buildControlFrame(Frame &frame) {
  frame.dst = PEER_ID;
  frame.src = NODE_ID;
  frame.seq = nextSeq++;
  frame.type = TYPE_CONTROL;
  frame.len = 3;
  frame.payload[0] = ledColorStart;
  frame.payload[1] = ledCount;
  frame.payload[2] = ledDurationSec;
}

/*
  开始发送一条控制命令。
  pendingFrame 保存当前等待 ACK 的帧，后续超时重发时仍然重发这一帧，而不是重新生成新 seq。
*/
void startCommand() {
  buildControlFrame(pendingFrame);
  retryCount = 0;
  alarmActive = false;
  alarmLevel = false;
  digitalWrite(ALARM_PB7, LOW);
  txState = TX_WAIT_ACK;
  lastSendAt = millis();
  sendFrame(pendingFrame);
}

/*
  处理收到的 ACK。

  关键判断条件：
  1. 主机当前必须真的在等 ACK。
  2. ACK payload[0] 必须等于 pendingFrame.seq。
  3. ACK payload[1] 必须等于 pendingFrame.type。
  4. ACK payload[2] 必须为 0，表示从机成功处理。

  这样可以避免旧 ACK、其他类型 ACK 或错误 ACK 被误认为本次发送成功。
*/
void handleAck(const Frame &frame) {
  if (txState != TX_WAIT_ACK) {
    return;
  }
  if (frame.len < 3) {
    return;
  }
  if (frame.payload[0] == pendingFrame.seq && frame.payload[1] == pendingFrame.type && frame.payload[2] == 0) {
    txState = TX_IDLE;
    alarmActive = false;
    alarmLevel = false;
    digitalWrite(ALARM_PB7, LOW);
    lastCommandAt = millis();
  }
}

/*
  处理从机发来的菜单参数上报帧。

  从机按 OK 后先把菜单参数发给主机，主机保存参数并回 ACK。
  如果主机当前空闲，就立刻用这些参数生成控制帧发回从机。
*/
void handleMenuReport(const Frame &frame) {
  if (frame.len < 3) {
    sendAck(frame.seq, frame.type, 1);
    return;
  }

  ledColorStart = frame.payload[0] % 3;
  ledCount = clampByte(frame.payload[1], 1, 3);
  ledDurationSec = clampByte(frame.payload[2], 1, 9);
  menuReportCount++;
  sendAck(frame.seq, frame.type, 0);

  if (txState == TX_IDLE) {
    startCommand();
  }
}

/*
  业务帧分发入口。
  readFrame 已经完成帧头、长度和 CRC 校验；这里再检查 dst/src，确认这帧确实是从机发给主机的。
*/
void handleFrame(const Frame &frame) {
  if (frame.dst != NODE_ID || frame.src != PEER_ID) {
    return;
  }

  if (frame.type == TYPE_ACK) {
    handleAck(frame);
  } else if (frame.type == TYPE_MENU_REPORT) {
    handleMenuReport(frame);
  } else {
    sendAck(frame.seq, frame.type, 1);
  }
}

/*
  主机发送调度。

  空闲时：每 5 秒发送一次当前控制参数。
  等 ACK 时：如果超过 ACK_TIMEOUT_MS 还没收到正确 ACK，就重发 pendingFrame。
  重发超过 MAX_RETRIES 后，启动 IO13/PB7 告警。
*/
void handleSender() {
  unsigned long now = millis();
  if (txState == TX_IDLE) {
    if (now - lastCommandAt >= SEND_PERIOD_MS) {
      startCommand();
    }
    return;
  }

  if (now - lastSendAt >= ACK_TIMEOUT_MS) {
    if (retryCount < MAX_RETRIES) {
      retryCount++;
      lastSendAt = now;
      sendFrame(pendingFrame);
    } else {
      alarmActive = true;
      txState = TX_IDLE;
      lastCommandAt = now;
    }
  }
}

/*
  ACK 最终失败后的可观察告警。
  alarmActive 为 true 时，PB7/IO13 每 200 ms 翻转一次。
*/
void handleAlarm() {
  if (!alarmActive) {
    return;
  }

  unsigned long now = millis();
  if (now - lastAlarmBlinkAt >= ALARM_BLINK_MS) {
    lastAlarmBlinkAt = now;
    alarmLevel = !alarmLevel;
    digitalWrite(ALARM_PB7, alarmLevel ? HIGH : LOW);
  }
}

void setup() {
  pinMode(ALARM_PB7, OUTPUT);
  digitalWrite(ALARM_PB7, LOW);
  Serial.begin(9600);
  lastCommandAt = millis() - SEND_PERIOD_MS;
}

void loop() {
  Frame rxFrame;
  if (readFrame(rxFrame)) {
    handleFrame(rxFrame);
  }
  handleSender();
  handleAlarm();
}