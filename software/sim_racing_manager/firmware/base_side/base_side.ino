/*
  base_side.ino
  ------------------------------------------------------------
  Receiver node (SparkFun Pro Micro, ATmega32U4, 5V/16MHz)

  Inputs:
    - CAN frame ID 0x100 from the sender node (via MCP2515 + TJA1050, SPI)
        byte0 bit0 = remote SW1, bit1 = remote SW2, byte1 = rolling counter
    - Load cell via HX711 (its own 2-wire interface, pins 8/9)
    - Two local switches (pins 4/5, to GND)
    - AS5600 magnetic angle sensor (I2C, pins 2/3)

  Output (USB serial, 115200, 20 lines/s), one CSV line per sample:
    t_ms,link,rsw1,rsw2,rcnt,lost,lsw1,lsw2,load_raw,load_units,angle_raw,angle_deg,mag

    link       1 = CAN frames arriving, 0 = none for > LINK_TIMEOUT_MS
    rsw1/rsw2  remote switches (forced to 0 when link = 0)
    rcnt       last received counter byte
    lost       total frames missed (from counter gaps)
    lsw1/lsw2  local switches (1 = closed)
    load_raw   HX711 reading minus tare offset
    load_units load_raw / LOAD_CAL_FACTOR
    angle_raw  AS5600 raw angle 0..4095, -1 if sensor not answering
    angle_deg  0.00..359.91
    mag        magnet status: OK / WEAK / STRONG / NONE / ERR

  Serial commands:
    t  -> tare the load cell

  Libraries:
    "mcp_can" by coryjfowler
    "HX711"   by Bogdan Necula (bogde)  -- same as your sketch
    Wire (built in)
  ------------------------------------------------------------
*/

#include <SPI.h>
#include <Wire.h>
#include <mcp_can.h>
#include "HX711.h"

// ---------------- Pins (Pro Micro) ----------------
const uint8_t PIN_CAN_CS  = 10;   // MCP2515 CS
const uint8_t PIN_CAN_INT = 7;    // MCP2515 INT (active LOW)
const uint8_t PIN_LSW1    = 4;    // local switch 1 -> GND
const uint8_t PIN_LSW2    = 5;    // local switch 2 -> GND
const uint8_t HX711_DOUT  = 8;
const uint8_t HX711_SCK   = 9;
// SPI fixed: SCK=15, MISO=14, MOSI=16     I2C fixed: SDA=2, SCL=3

// ---------------- CAN ----------------
const uint32_t CAN_RX_ID = 0x100;
const uint8_t  CAN_SPEED = CAN_500KBPS;   // must match sender
const uint8_t  CAN_CLOCK = MCP_8MHZ;      // MCP_16MHZ if your module has a 16 MHz crystal

// ---------------- AS5600 ----------------
const uint8_t AS5600_ADDR      = 0x36;
const uint8_t AS5600_STATUS    = 0x0B;
const uint8_t AS5600_RAW_ANGLE = 0x0C;    // 0x0C (hi) / 0x0D (lo)

// ---------------- Load cell ----------------
// Calibrate: put a known weight on, read load_raw, set factor = load_raw / weight
const float LOAD_CAL_FACTOR = 1.0f;

// ---------------- Timing ----------------
const unsigned long DEBOUNCE_MS     = 20;
const unsigned long LINK_TIMEOUT_MS = 300;   // sender heartbeat is 100 ms
const unsigned long OUTPUT_MS       = 50;    // 20 Hz output

MCP_CAN CAN(PIN_CAN_CS);
HX711   scale;

// ---------------- State ----------------
struct Debounced {
  uint8_t pin;
  bool stable;
  bool lastRaw;
  unsigned long lastChange;
};
Debounced lsw1 = { PIN_LSW1, false, false, 0 };
Debounced lsw2 = { PIN_LSW2, false, false, 0 };

bool     canOk        = false;
uint8_t  remoteBits   = 0;
uint8_t  remoteCnt    = 0;
bool     haveFrame    = false;
uint32_t lostFrames   = 0;
unsigned long lastFrameTime = 0;

bool     hxOk         = false;
long     loadRaw      = 0;

unsigned long lastOutput = 0;

// ------------------------------------------------------------
void updateSwitch(Debounced &s) {
  bool raw = (digitalRead(s.pin) == LOW);
  unsigned long now = millis();
  if (raw != s.lastRaw) { s.lastRaw = raw; s.lastChange = now; }
  if ((now - s.lastChange) >= DEBOUNCE_MS) s.stable = raw;
}

// Drain every pending frame from the MCP2515
void pollCan() {
  if (!canOk) return;
  while (digitalRead(PIN_CAN_INT) == LOW || CAN.checkReceive() == CAN_MSGAVAIL) {
    unsigned long id;
    byte len;
    byte buf[8];
    if (CAN.readMsgBuf(&id, &len, buf) != CAN_OK) break;

    bool extended = (id & 0x80000000UL) != 0;
    bool remote   = (id & 0x40000000UL) != 0;
    id &= 0x1FFFFFFFUL;

    if (!extended && !remote && id == CAN_RX_ID && len >= 2) {
      if (haveFrame) {
        uint8_t expected = remoteCnt + 1;
        lostFrames += (uint8_t)(buf[1] - expected);   // wraps correctly at 255
      }
      remoteBits    = buf[0] & 0x03;
      remoteCnt     = buf[1];
      haveFrame     = true;
      lastFrameTime = millis();
    }
  }
}

// Non-blocking: only read when the HX711 has a new conversion
void pollLoadCell() {
  if (scale.is_ready()) {
    loadRaw = scale.read() - scale.get_offset();
    hxOk = true;
  }
}

bool as5600Read(uint8_t reg, uint8_t *dst, uint8_t n) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dst[i] = Wire.read();
  return true;
}

// Returns raw angle 0..4095, or -1 on bus error. Fills magnet status text.
int readAngle(const __FlashStringHelper **mag) {
  uint8_t st;
  uint8_t a[2];
  if (!as5600Read(AS5600_STATUS, &st, 1) || !as5600Read(AS5600_RAW_ANGLE, a, 2)) {
    *mag = F("ERR");
    return -1;
  }
  if (!(st & 0x20))      *mag = F("NONE");    // MD: magnet not detected
  else if (st & 0x10)    *mag = F("WEAK");    // ML: too far / weak
  else if (st & 0x08)    *mag = F("STRONG");  // MH: too close / strong
  else                   *mag = F("OK");
  return ((a[0] & 0x0F) << 8) | a[1];
}

void handleSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't' || c == 'T') {
      scale.tare(10);
      Serial.println(F("# tared"));
    }
  }
}

// ------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) { }   // don't hang without USB

  pinMode(PIN_LSW1, INPUT_PULLUP);
  pinMode(PIN_LSW2, INPUT_PULLUP);
  pinMode(PIN_CAN_INT, INPUT_PULLUP);

  // I2C for AS5600
  Wire.begin();
  Wire.setClock(400000);

  // HX711
  scale.begin(HX711_DOUT, HX711_SCK);
  delay(500);
  if (scale.is_ready()) {
    scale.tare(10);
    Serial.println(F("# HX711 ready, tared"));
  } else {
    Serial.println(F("# HX711 not found"));
  }

  // MCP2515 (a few tries, then carry on so the other data still streams)
  for (uint8_t i = 0; i < 5 && !canOk; i++) {
    canOk = (CAN.begin(MCP_ANY, CAN_SPEED, CAN_CLOCK) == CAN_OK);
    if (!canOk) delay(200);
  }
  if (canOk) {
    CAN.setMode(MCP_NORMAL);
    Serial.println(F("# MCP2515 ready"));
  } else {
    Serial.println(F("# MCP2515 init FAILED - check wiring / crystal setting"));
  }

  // Seed switch debounce
  lsw1.lastRaw = lsw1.stable = (digitalRead(PIN_LSW1) == LOW);
  lsw2.lastRaw = lsw2.stable = (digitalRead(PIN_LSW2) == LOW);

  Serial.println(F("t_ms,link,rsw1,rsw2,rcnt,lost,lsw1,lsw2,load_raw,load_units,angle_raw,angle_deg,mag"));
}

void loop() {
  pollCan();
  pollLoadCell();
  updateSwitch(lsw1);
  updateSwitch(lsw2);
  handleSerialCommands();

  unsigned long now = millis();
  if (now - lastOutput < OUTPUT_MS) return;
  lastOutput = now;

  bool link = haveFrame && (now - lastFrameTime) <= LINK_TIMEOUT_MS;
  uint8_t rb = link ? remoteBits : 0;   // fail-safe: remote switches off when link lost

  const __FlashStringHelper *mag;
  int angleRaw = readAngle(&mag);
  float angleDeg = (angleRaw >= 0) ? angleRaw * (360.0f / 4096.0f) : -1.0f;

  Serial.print(now);                       Serial.print(',');
  Serial.print(link ? 1 : 0);              Serial.print(',');
  Serial.print(rb & 0x01 ? 1 : 0);         Serial.print(',');
  Serial.print(rb & 0x02 ? 1 : 0);         Serial.print(',');
  Serial.print(remoteCnt);                 Serial.print(',');
  Serial.print(lostFrames);                Serial.print(',');
  Serial.print(lsw1.stable ? 1 : 0);       Serial.print(',');
  Serial.print(lsw2.stable ? 1 : 0);       Serial.print(',');
  Serial.print(hxOk ? loadRaw : 0);        Serial.print(',');
  Serial.print(hxOk ? loadRaw / LOAD_CAL_FACTOR : 0.0f, 2); Serial.print(',');
  Serial.print(angleRaw);                  Serial.print(',');
  Serial.print(angleDeg, 2);               Serial.print(',');
  Serial.println(mag);
}