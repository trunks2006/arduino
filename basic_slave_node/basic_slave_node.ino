#include <LiquidCrystal.h>

const byte NODE_ID = 0x02;
const byte PEER_ID = 0x01;
const byte SOF_1 = 0x55;
const byte SOF_2 = 0xAA;
const byte MAX_PAYLOAD = 8;
const byte TYPE_CONTROL = 0x10;
const byte TYPE_ACK = 0x80;

const byte LCD_RS_PH4 = 7;
const byte LCD_E_PH5 = 8;
const byte LCD_D4_PH6 = 9;
const byte LCD_D5_PB4 = 10;
const byte LCD_D6_PB5 = 11;
const byte LCD_D7_PB6 = 12;
const byte POT_PF0_ADC0 = A0;
const byte LM35_PF1_ADC1 = A1;

const unsigned long SENSOR_PERIOD_MS = 500;
const unsigned long LCD_PERIOD_MS = 500;

struct Frame {
  byte dst;
  byte src;
  byte seq;
  byte type;
  byte len;
  byte payload[MAX_PAYLOAD];
};

LiquidCrystal lcd(LCD_RS_PH4, LCD_E_PH5, LCD_D4_PH6, LCD_D5_PB4, LCD_D6_PB5, LCD_D7_PB6);

unsigned long lastSensorAt = 0;
unsigned long lastLcdAt = 0;
unsigned long rxFrameCount = 0;
unsigned long ackCount = 0;
int potPercent = 0;
float temperatureC = 0.0;
byte lastSeq = 0;
byte lastCommand = 0;
char statusText[9] = "WAIT";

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
  ackCount++;
}

void handleFrame(const Frame &frame) {
  if (frame.dst != NODE_ID || frame.src != PEER_ID) {
    return;
  }
  rxFrameCount++;
  lastSeq = frame.seq;
  if (frame.type != TYPE_CONTROL || frame.len < 2) {
    sendAck(frame.seq, frame.type, 1);
    strncpy(statusText, "BAD", sizeof(statusText));
    return;
  }
  lastCommand = frame.payload[0];
  sendAck(frame.seq, frame.type, 0);
  strncpy(statusText, "RX OK", sizeof(statusText));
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

void updateLcd() {
  unsigned long now = millis();
  if (now - lastLcdAt < LCD_PERIOD_MS) {
    return;
  }
  lastLcdAt = now;

  char line[17];
  lcd.setCursor(0, 0);
  snprintf(line, sizeof(line), "%-4s S%03u A%03lu", statusText, lastSeq, ackCount % 1000UL);
  lcd.print(line);

  lcd.setCursor(0, 1);
  snprintf(line, sizeof(line), "T:%02dC P:%03d C%02u", (int)(temperatureC + 0.5), potPercent, lastCommand);
  lcd.print(line);
}

void setup() {
  Serial.begin(9600);
  lcd.begin(16, 2);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("BASIC SLAVE");
  lcd.setCursor(0, 1);
  lcd.print("WAIT FRAME");
}

void loop() {
  Frame rxFrame;
  if (readFrame(rxFrame)) {
    handleFrame(rxFrame);
  }
  updateSensors();
  updateLcd();
}