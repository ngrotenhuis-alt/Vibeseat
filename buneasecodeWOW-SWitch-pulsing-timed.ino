/*
  ESP32-S3  ->  2x 74HC595 (daisy-chained)  ->  DMOS driver  ->  10 DC motors

  Each analog input controls one shift-register output (one motor). When its
  reading goes above THRESHOLD, that motor vibrates: it pulses on and off at
  PULSE_PERIOD_MS. Each motor has its own time slot in the cycle, so no two
  motors ever switch on at the same instant.

  A motor that vibrates nonstop for MAX_ON_MS is forced to rest for REST_MS,
  then resumes if its sensor is still triggered.

  TODO (future version): limit to 6 motors on at once - 3 per group - picking
  the inputs that reach the threshold first or read highest.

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

// A motor turns ON when its reading goes above THRESHOLD (readings are 0-4095).
// It turns OFF when the reading drops to THRESHOLD - HYSTERESIS or lower.
// The gap stops a motor from flickering on/off when a reading sits right at
// the threshold. Set HYSTERESIS to 0 for a plain on/off at THRESHOLD.
const int THRESHOLD  = 4050;
const int HYSTERESIS = 100;

// Vibration: a triggered motor pulses on and off.
//   PULSE_PERIOD_MS : one full on+off cycle (33 ms = about 30 Hz)
//   ON_TIME_MS      : how long the motor is on in each cycle. More on-time
//                     means stronger vibration at the same frequency.
//                     Set it equal to PULSE_PERIOD_MS for steady (no pulsing).
const unsigned long PULSE_PERIOD_MS = 33;
const unsigned long ON_TIME_MS      = 17;

// Rest: a motor that vibrates nonstop for MAX_ON_MS is turned off for
// REST_MS, then resumes if its sensor is still triggered.
// Set MAX_ON_MS to 0 to turn the rest feature off.
const unsigned long MAX_ON_MS = 10000;   // 10 seconds
const unsigned long REST_MS   = 2000;    // 2 seconds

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
//   chip     : 1 = first 595 (wired to the ESP32), 2 = second 595 (daisy-chained)
//   output   : 'A' to 'H'  (QA to QH)
struct Motor {
  int  inputPin;
  int  chip;
  char output;
};

Motor motors[] = {
  // inputPin, chip, output
  // --- Group 1 ---
  {  4, 1, 'B' },
  {  5, 1, 'C' },
  {  6, 1, 'D' },
  {  7, 1, 'E' },
  { 15, 2, 'A' },

  // --- Group 2 ---
  { 11, 2, 'B' },
  { 10, 2, 'C' },
  {  9, 2, 'D' },
  {  8, 2, 'E' },
  { 18, 2, 'F' },
};

// ===========================================================================

const int NUM_MOTORS = sizeof(motors) / sizeof(motors[0]);
const int NUM_SYSTEM_ON_PINS = sizeof(SYSTEM_ON_PINS) / sizeof(SYSTEM_ON_PINS[0]);
bool triggered[NUM_MOTORS];      // is each sensor above threshold (with hysteresis)
uint16_t lastWritten = 0xFFFF;   // last 16 bits sent to the chips

// Pulse timing, in microseconds
const uint64_t PERIOD_US  = PULSE_PERIOD_MS * 1000ULL;
const uint64_t ON_TIME_US = ON_TIME_MS * 1000ULL;
uint64_t currentCycle[NUM_MOTORS];  // which pulse cycle each motor is in
bool runThisCycle[NUM_MOTORS];      // does each motor pulse during its current cycle

// Rest timing, in milliseconds
unsigned long runningSince[NUM_MOTORS];  // when each motor's nonstop run began
bool resting[NUM_MOTORS];                // is each motor in a forced rest
unsigned long restStart[NUM_MOTORS];     // when that rest began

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

// Set the system-on pins HIGH (system on) or LOW (system off).
void writeSystemOnPins() {
  for (int i = 0; i < NUM_SYSTEM_ON_PINS; i++) {
    digitalWrite(SYSTEM_ON_PINS[i], systemOn ? HIGH : LOW);
  }
}

// Turn the whole system on or off. A future external button can call this too.
void setSystem(bool on) {
  systemOn = on;
  if (!on) {
    writeShiftRegisters(0);   // stop every motor right away
  }
  writeSystemOnPins();
  Serial.println(on ? "System ON" : "System OFF");
}

void printStatus() {
  Serial.println(systemOn ? "System is ON" : "System is OFF");
  for (int i = 0; i < NUM_MOTORS; i++) {
    Serial.printf("  GPIO %2d -> chip %d Q%c : reading %4d  motor %s\n",
                  motors[i].inputPin, motors[i].chip, motors[i].output,
                  analogRead(motors[i].inputPin),
                  resting[i] ? "resting" :
                  (systemOn && triggered[i]) ? "vibrating" : "off");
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
    currentCycle[i] = 0;
    runThisCycle[i] = false;
    runningSince[i] = 0;
    resting[i] = false;
    restStart[i] = 0;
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

  uint16_t bits = 0;

  for (int i = 0; i < NUM_MOTORS; i++) {
    int reading = analogRead(motors[i].inputPin);

    if (reading > THRESHOLD) {
      triggered[i] = true;
    } else if (reading <= THRESHOLD - HYSTERESIS) {
      triggered[i] = false;
    }
    // Between the two levels: keep the current state.

    // Rest check: has this motor been vibrating nonstop for too long?
    unsigned long nowMs = millis();
    bool wantsToRun = systemOn && triggered[i];

    if (resting[i] && nowMs - restStart[i] >= REST_MS) {
      resting[i] = false;                 // rest is over
    }

    if (!wantsToRun || resting[i]) {
      runningSince[i] = nowMs;            // not running: keep the run timer at zero
    } else if (MAX_ON_MS > 0 && nowMs - runningSince[i] >= MAX_ON_MS) {
      resting[i] = true;                  // ran too long: start a rest
      restStart[i] = nowMs;
    }

    bool canRun = wantsToRun && !resting[i];

    // Where is this motor in its pulse cycle? Each motor's cycle is shifted
    // by its own slot (period / number of motors), so start times never line up.
    uint64_t slotUs = (PERIOD_US * i) / NUM_MOTORS;
    uint64_t t      = esp_timer_get_time() + PERIOD_US - slotUs;
    uint64_t cycle  = t / PERIOD_US;
    uint64_t phase  = t % PERIOD_US;   // 0 = start of this motor's slot

    // Only decide to start a motor at the beginning of its own slot.
    if (cycle != currentCycle[i]) {
      currentCycle[i] = cycle;
      runThisCycle[i] = canRun;
    }
    // But stop right away if the sensor drops, the system turns off, or a rest
    // starts (stopping causes no current surge).
    if (!canRun) {
      runThisCycle[i] = false;
    }

    if (runThisCycle[i] && phase < ON_TIME_US) {
      bits |= (uint16_t)(1u << outputBit(motors[i]));
    }
  }

  if (bits != lastWritten) {
    writeShiftRegisters(bits);
  }
}