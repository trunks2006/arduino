const byte NODE_ID = 0x01;
const byte PEER_ID = 0x02;
const byte SOF_1 = 0x55;
const byte SOF_2 = 0xAA;
const byte MAX_PAYLOAD = 8;
const byte TYPE_CONTROL = 0x10;
const byte TYPE_ACK = 0x80;
const byte ALARM_PB7 = 13;
const unsigned long SEND_PERIOD_MS = 2000;
const unsigned long ACK_TIMEOUT_MS = 700;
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
byte commandValue = 0;
byte retryCount = 0;
bool alarmActive = false;
bool alarmLevel = false;
unsigned long lastSendAt = 0;
unsigned long lastCommandAt = 0;
unsigned long lastAlarmBlinkAt = 0;

void sendFrame(const Frame &frame) {
  Serial.write(SOF_1);
  Serial.write(SOF_2);
  Serial.write(frame.dst);
  Serial.write(frame.src);
  Serial.write(frame.seq);
  Serial.write(frame.type);
  Serial.write(frame.len);
  for (byte i = 0; i < frame.len; i++) {
    Serial.write(frame.payload[i]);
  }
  Serial.flush();
}

bool readFrame(Frame &frame) {
  static byte state = 0;
  static byte index = 0;
  static byte buffer[5 + MAX_PAYLOAD];
  static byte expectedLen = 0;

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
        break;
      case 2:
        buffer[index++] = value;
        if (index == 5) {
          expectedLen = buffer[4];
          if (expectedLen > MAX_PAYLOAD) {
            state = 0;
          } else if (expectedLen == 0) {
            state = 4;
          } else {
            state = 3;
          }
        }
        break;
      case 3:
        buffer[index++] = value;
        if (index == 5 + expectedLen) {
          state = 4;
        }
        break;
      case 4:
        frame.dst = buffer[0];
        frame.src = buffer[1];
        frame.seq = buffer[2];
        frame.type = buffer[3];
        frame.len = buffer[4];
        for (byte i = 0; i < frame.len; i++) {
          frame.payload[i] = buffer[5 + i];
        }
        state = 0;
        return true;
    }
  }
  return false;
}

void buildControlFrame(Frame &frame) {
  frame.dst = PEER_ID;
  frame.src = NODE_ID;
  frame.seq = nextSeq++;
  frame.type = TYPE_CONTROL;
  frame.len = 2;
  frame.payload[0] = commandValue++;
  frame.payload[1] = commandValue;
}

void startCommand() {
  buildControlFrame(pendingFrame);
  retryCount = 0;
  alarmActive = false;
  digitalWrite(ALARM_PB7, LOW);
  txState = TX_WAIT_ACK;
  lastSendAt = millis();
  sendFrame(pendingFrame);
}

void handleAck(const Frame &frame) {
  if (txState != TX_WAIT_ACK) {
    return;
  }
  if (frame.dst != NODE_ID || frame.src != PEER_ID || frame.type != TYPE_ACK || frame.len < 3) {
    return;
  }
  if (frame.payload[0] == pendingFrame.seq && frame.payload[1] == pendingFrame.type && frame.payload[2] == 0) {
    txState = TX_IDLE;
    lastCommandAt = millis();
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
  if (now - lastAlarmBlinkAt >= 200) {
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
    handleAck(rxFrame);
  }
  handleSender();
  handleAlarm();
}