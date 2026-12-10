/*
  ESP32-S3  ->  2x 74HC595 (daisy-chained)  ->  DMOS driver  ->  10 DC motors

  Each analog input controls one motor. A motor is "triggered" when its
  reading goes above THRESHOLD.

  The motors are split into two sides. On each side, only ONE motor is on at
  a time: the side takes turns through its triggered motors, running each for
  ON_TIME_MS. Between turns, every motor on that side is off for SWITCH_GAP_MS
  so two motors never start up at the same moment. If only one motor on a
  side is triggered, it just stays on.

  On/off switch: a 2-pin switch wired from 3.3V to SWITCH_PIN.
    closed = system on, open = system off (all motors stop immediately)

  Serial Monitor command (115200 baud):
    status  - print every input reading and motor state

  Shift-register wiring:
    ESP32 SER_PIN   -> 595 #1 SER          (chip pin 14)
    ESP32 SRCLK_PIN -> SRCLK on BOTH chips (chip pin 11)
    ESP32 RCLK_PIN  -> RCLK  on BOTH chips (chip pin 12)
    595 #1 QH'      -> 595 #2 SER          (chip pin 9 -> chip pin 14)
    OE    (chip pin 13) -> GND on both chips (or see OE_PIN below)
    SRCLR (chip pin 10) -> VCC on both chips
*/

// ======================= SETTINGS: change as needed =======================

// Shift-register control pins
const int SER_PIN   = 12;   // data
const int SRCLK_PIN = 14;   // shift clock
const int RCLK_PIN  = 13;   // latch clock

// Optional: an ESP32 pin wired to OE (chip pin 13) on both 595s, with a
// 10k pull-up resistor from OE to VCC. This keeps every motor off while the
// ESP32 boots. Leave it at -1 if OE is tied straight to GND.
const int OE_PIN = -1;

// A motor is triggered when its reading goes above THRESHOLD (0-4095).
// It stops being triggered when the reading drops to THRESHOLD - HYSTERESIS
// or lower. The gap stops flickering when a reading sits right at the
// threshold. Set HYSTERESIS to 0 for a plain on/off at THRESHOLD.
const int THRESHOLD  = 4050;
const int HYSTERESIS = 100;

// Taking turns on each side:
//   ON_TIME_MS    : how long each motor runs during its turn
//   SWITCH_GAP_MS : all-off pause between one motor stopping and the next
//                   starting. Also the minimum time between ANY two motor
//                   starts, so the two sides never start motors together.
const unsigned long ON_TIME_MS    = 1000;
const unsigned long SWITCH_GAP_MS = 10;

// On/off switch: a 2-pin switch wired from 3.3V to this pin.
// Closed = system on, open = system off. The pin's built-in pull-down
// resistor holds it LOW while the switch is open.
const int SWITCH_PIN = 37;

// How long (ms) the switch must stay in a new position before it counts.
// This ignores the brief contact "bounce" when a switch is flipped.
const int DEBOUNCE_MS = 50;

// These pins go HIGH while the system is on, and LOW while it is off.
const int SYSTEM_ON_PINS[] = { 1, 2 };

// Which input controls which shift-register output.
//   inputPin : ESP32 analog pin
//   side     : 1 or 2. Only one motor per side is on at a time.
//   chip     : 1 = first 595 (wired to the ESP32), 2 = second 595 (daisy-chained)
//   output   : 'A' to 'H'  (QA to QH)
struct Motor {
  int  inputPin;
  int  side;
  int  chip;
  char output;
};

Motor motors[] = {
  // inputPin, side, chip, output
  // --- Side 1 ---
  {  4, 1, 1, 'B' },
  {  5, 1, 1, 'C' },
  {  6, 1, 1, 'D' },
  {  7, 1, 1, 'E' },
  { 15, 1, 2, 'A' },

  // --- Side 2 ---
  { 11, 2, 2, 'B' },
  { 10, 2, 2, 'C' },
  {  9, 2, 2, 'D' },
  {  8, 2, 2, 'E' },
  { 18, 2, 2, 'F' },
};

// ===========================================================================

const int NUM_SIDES = 2;
const int NUM_MOTORS = sizeof(motors) / sizeof(motors[0]);
const int NUM_SYSTEM_ON_PINS = sizeof(SYSTEM_ON_PINS) / sizeof(SYSTEM_ON_PINS[0]);

bool triggered[NUM_MOTORS];      // is each sensor above threshold (with hysteresis)
uint16_t lastWritten = 0xFFFF;   // last 16 bits sent to the chips

// Per side (index 0 = side 1, index 1 = side 2)
int activeMotor[NUM_SIDES];          // motor currently on, or -1 for none
int lastMotor[NUM_SIDES];            // motor that had the most recent turn
unsigned long onSince[NUM_SIDES];    // when the current turn began (ms)
unsigned long offSince[NUM_SIDES];   // when the side last turned a motor off (ms)

unsigned long lastStartMs = 0;       // when any motor last started (ms)

bool systemOn = false;               // set from the switch position at startup
bool lastSwitchReading = false;      // most recent raw switch reading
unsigned long lastSwitchChange = 0;  // when that reading last changed (ms)

// Bit 0-7 = chip 1 QA-QH, bit 8-15 = chip 2 QA-QH
int outputBit(const Motor &m) {
  return (m.chip - 1) * 8 + (toupper(m.output) - 'A');
}

// Send 16 bits to the two daisy-chained 595s and latch them to the outputs.
void writeShiftRegisters(uint16_t bits) {
  digitalWrite(RCLK_PIN, LOW);
  shiftOut(SER_PIN, SRCLK_PIN, MSBFIRST, (bits >> 8) & 0xFF);  // chip 2 first (far end of chain)
  shiftOut(SER_PIN, SRCLK_PIN, MSBFIRST, bits & 0xFF);         // then chip 1
  digitalWrite(RCLK_PIN, HIGH);                                // update the Q outputs
  lastWritten = bits;
}

// Next triggered motor on a side, searching in table order after motor
// 'after' and wrapping around. Can return 'after' itself if it's the only one.
// Returns -1 if no motor on that side is triggered.
int nextTriggered(int side, int after) {
  for (int k = 1; k <= NUM_MOTORS; k++) {
    int i = (after + k + NUM_MOTORS) % NUM_MOTORS;
    if (motors[i].side == side && triggered[i]) {
      return i;
    }
  }
  return -1;
}

// Turn off the active motor on a side (index s = side - 1).
void stopSide(int s, unsigned long nowMs) {
  if (activeMotor[s] >= 0) {
    lastMotor[s] = activeMotor[s];
  }
  activeMotor[s] = -1;
  offSince[s] = nowMs;
}

// Set the system-on pins HIGH (system on) or LOW (system off).
void writeSystemOnPins() {
  for (int i = 0; i < NUM_SYSTEM_ON_PINS; i++) {
    digitalWrite(SYSTEM_ON_PINS[i], systemOn ? HIGH : LOW);
  }
}

// Turn the whole system on or off.
void setSystem(bool on) {
  systemOn = on;
  if (!on) {
    for (int s = 0; s < NUM_SIDES; s++) {
      stopSide(s, millis());
    }
    writeShiftRegisters(0);   // stop every motor right away
  }
  writeSystemOnPins();
  Serial.println(on ? "System ON" : "System OFF");
}

void printStatus() {
  Serial.println(systemOn ? "System is ON" : "System is OFF");
  for (int i = 0; i < NUM_MOTORS; i++) {
    bool isOn = (activeMotor[motors[i].side - 1] == i);
    Serial.printf("  GPIO %2d (side %d) -> chip %d Q%c : reading %4d  motor %s\n",
                  motors[i].inputPin, motors[i].side, motors[i].chip, motors[i].output,
                  analogRead(motors[i].inputPin),
                  isOn ? "ON" : (systemOn && triggered[i]) ? "waiting" : "off");
  }
}

// Turn the system on/off to match the switch, once the switch has settled.
void checkSwitch() {
  bool reading = (digitalRead(SWITCH_PIN) == HIGH);

  if (reading != lastSwitchReading) {   // switch moved (or is bouncing)
    lastSwitchReading = reading;
    lastSwitchChange = millis();
  }

  if (reading != systemOn && millis() - lastSwitchChange >= DEBOUNCE_MS) {
    setSystem(reading);
  }
}

void checkSerial() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();

  if (cmd == "status")        printStatus();
  else if (cmd.length() > 0)  Serial.println("Unknown command. Type: status");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);   // works with any Serial Monitor line-ending setting

  pinMode(SER_PIN, OUTPUT);
  pinMode(SRCLK_PIN, OUTPUT);
  pinMode(RCLK_PIN, OUTPUT);
  digitalWrite(SRCLK_PIN, LOW);

  writeShiftRegisters(0);   // every motor off

  if (OE_PIN >= 0) {
    pinMode(OE_PIN, OUTPUT);
    digitalWrite(OE_PIN, LOW);   // OE is active-low: LOW = outputs enabled
  }

  for (int i = 0; i < NUM_SYSTEM_ON_PINS; i++) {
    pinMode(SYSTEM_ON_PINS[i], OUTPUT);
  }
  writeSystemOnPins();

  analogReadResolution(12);      // readings are 0-4095

  for (int i = 0; i < NUM_MOTORS; i++) {
    triggered[i] = false;
  }
  for (int s = 0; s < NUM_SIDES; s++) {
    activeMotor[s] = -1;
    lastMotor[s] = -1;
    onSince[s] = 0;
    offSince[s] = 0;
  }

  pinMode(SWITCH_PIN, INPUT_PULLDOWN);
  lastSwitchReading = (digitalRead(SWITCH_PIN) == HIGH);

  Serial.println();
  Serial.println("Motor controller ready. Use the switch to turn on/off. Type 'status' for readings.");
  setSystem(lastSwitchReading);   // start in whatever position the switch is in
}

void loop() {
  checkSwitch();
  checkSerial();

  // 1. Read every sensor.
  for (int i = 0; i < NUM_MOTORS; i++) {
    int reading = analogRead(motors[i].inputPin);

    if (reading > THRESHOLD) {
      triggered[i] = true;
    } else if (reading <= THRESHOLD - HYSTERESIS) {
      triggered[i] = false;
    }
    // Between the two levels: keep the current state.
  }

  // 2. Each side picks which one motor (if any) is on.
  unsigned long nowMs = millis();
  uint16_t bits = 0;

  for (int s = 0; s < NUM_SIDES; s++) {
    int side = s + 1;
    int a = activeMotor[s];

    // Should the current motor stop?
    if (a >= 0) {
      if (!systemOn || !triggered[a]) {
        stopSide(s, nowMs);                       // sensor dropped: stop now
      } else if (nowMs - onSince[s] >= ON_TIME_MS) {
        if (nextTriggered(side, a) == a) {
          onSince[s] = nowMs;                     // it's the only one: stay on
        } else {
          stopSide(s, nowMs);                     // turn's over: hand off
        }
      }
    }

    // Start the next motor once the gap has passed (on this side, and since
    // any motor on either side last started).
    if (activeMotor[s] < 0 && systemOn &&
        nowMs - offSince[s] >= SWITCH_GAP_MS &&
        nowMs - lastStartMs >= SWITCH_GAP_MS) {
      int next = nextTriggered(side, lastMotor[s]);
      if (next >= 0) {
        activeMotor[s] = next;
        onSince[s] = nowMs;
        lastStartMs = nowMs;
      }
    }

    if (activeMotor[s] >= 0) {
      bits |= (uint16_t)(1u << outputBit(motors[activeMotor[s]]));
    }
  }

  if (bits != lastWritten) {
    writeShiftRegisters(bits);
  }
}