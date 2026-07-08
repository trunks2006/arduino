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

struct Frame {
  byte dst;
  byte src;
  byte seq;
  byte type;
  byte len;
  byte payload[MAX_PAYLOAD];
};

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
