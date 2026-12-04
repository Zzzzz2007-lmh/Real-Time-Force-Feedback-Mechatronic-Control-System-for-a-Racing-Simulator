/*
  wheel_on_board.ino
  ------------------------------------------------------------
  Reads two switches on a SparkFun Pro Micro (ATmega32U4, 5V/16MHz),
  packs their states into one CAN frame, and sends it through an
  MCP2515 + TJA1050 CAN module.

  Library: "mcp_can" by coryjfowler
           (Arduino IDE -> Library Manager -> search "mcp_can")

  CAN frame layout (ID 0x100, standard 11-bit, DLC = 2):
    Byte 0 : bit0 = Switch 1 (1 = pressed / closed)
             bit1 = Switch 2 (1 = pressed / closed)
             bit2..7 = 0
    Byte 1 : rolling counter (0..255), lets the receiver detect lost frames

  A frame is sent immediately when either switch changes, and again
  every HEARTBEAT_MS even if nothing changed.
  ------------------------------------------------------------
*/

#include <SPI.h>
#include <mcp_can.h>

// ---------------- Pin assignments (Pro Micro) ----------------
const uint8_t PIN_CAN_CS  = 10;   // MCP2515 CS
const uint8_t PIN_CAN_INT = 7;    // MCP2515 INT (not used for TX, wired for future RX)
const uint8_t PIN_SW1     = 4;    // Switch 1 -> GND when closed
const uint8_t PIN_SW2     = 5;    // Switch 2 -> GND when closed
// SPI is fixed on the 32U4: SCK=15, MISO=14, MOSI=16

// ---------------- CAN settings ----------------
const uint32_t CAN_TX_ID    = 0x100;      // standard 11-bit ID
const uint8_t  CAN_SPEED    = CAN_500KBPS; // must match the rest of the bus
const uint8_t  CAN_CLOCK    = MCP_8MHZ;    // crystal on the module (8 MHz on most blue boards; check the can)

// ---------------- Timing ----------------
const unsigned long DEBOUNCE_MS  = 20;
const unsigned long HEARTBEAT_MS = 100;

MCP_CAN CAN(PIN_CAN_CS);

// Debounce state per switch
struct Debounced {
  uint8_t pin;
  bool stable;          // debounced state (true = pressed)
  bool lastRaw;
  unsigned long lastChange;
};

Debounced sw1 = { PIN_SW1, false, false, 0 };
Debounced sw2 = { PIN_SW2, false, false, 0 };

uint8_t  lastSentBits = 0xFF;   // force a send on first loop
uint8_t  counter      = 0;
unsigned long lastSendTime = 0;

// Returns true if the debounced state changed
bool updateSwitch(Debounced &s) {
  bool raw = (digitalRead(s.pin) == LOW);   // pull-up: LOW = pressed
  unsigned long now = millis();

  if (raw != s.lastRaw) {
    s.lastRaw = raw;
    s.lastChange = now;
  }
  if ((now - s.lastChange) >= DEBOUNCE_MS && raw != s.stable) {
    s.stable = raw;
    return true;
  }
  return false;
}

void sendSwitches(uint8_t bits) {
  uint8_t data[2];
  data[0] = bits;
  data[1] = counter++;

  byte result = CAN.sendMsgBuf(CAN_TX_ID, 0 /* std frame */, sizeof(data), data);

  if (Serial) {
    Serial.print(F("TX 0x"));
    Serial.print(CAN_TX_ID, HEX);
    Serial.print(F("  SW1="));
    Serial.print(bits & 0x01 ? 1 : 0);
    Serial.print(F(" SW2="));
    Serial.print(bits & 0x02 ? 1 : 0);
    Serial.print(F("  cnt="));
    Serial.print(data[1]);
    Serial.println(result == CAN_OK ? F("  OK") : F("  FAIL (no ACK / bus error?)"));
  }
}

void setup() {
  Serial.begin(115200);
  // Wait up to 2 s for USB serial so early messages are visible, but don't hang without a PC
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) { }

  pinMode(PIN_SW1, INPUT_PULLUP);
  pinMode(PIN_SW2, INPUT_PULLUP);
  pinMode(PIN_CAN_INT, INPUT);

  // Initialise MCP2515, retry until it answers
  while (CAN.begin(MCP_ANY, CAN_SPEED, CAN_CLOCK) != CAN_OK) {
    Serial.println(F("MCP2515 init failed - check wiring / crystal setting. Retrying..."));
    delay(500);
  }
  CAN.setMode(MCP_NORMAL);   // leave loopback/config mode, go live on the bus
  Serial.println(F("MCP2515 ready."));

  // Seed debounce with the current state
  sw1.lastRaw = sw1.stable = (digitalRead(PIN_SW1) == LOW);
  sw2.lastRaw = sw2.stable = (digitalRead(PIN_SW2) == LOW);
}

void loop() {
  updateSwitch(sw1);
  updateSwitch(sw2);

  uint8_t bits = (sw1.stable ? 0x01 : 0x00) |
                 (sw2.stable ? 0x02 : 0x00);

  unsigned long now = millis();
  if (bits != lastSentBits || (now - lastSendTime) >= HEARTBEAT_MS) {
    sendSwitches(bits);
    lastSentBits = bits;
    lastSendTime = now;
  }
}