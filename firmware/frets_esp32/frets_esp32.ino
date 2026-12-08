// Fret carriages on an ESP32. Same serial protocol as the Uno sketch, so the GUI doesn't change.
// FastAccelStepper makes the step pulses in hardware, so all six carriages keep full speed together.
// TMC2209 STEP/DIR at 1/8 step, EN tied low. Power the drivers' VDD from the ESP32's 3.3V pin.
// Each carriage has its own home switch to GND.
// Serial 115200, one command per line:
//   H [i]        home all, or carriage i
//   M i steps    move to an absolute position
//   J i steps    move by an offset, allowed before homing
//   V speed acc  max speed (steps/s) and acceleration (steps/s^2)
// Reports "F p0 .. p5 homedmask switchmask" every 50 ms (unused carriages read 0).
#include <FastAccelStepper.h>

const uint8_t N = 5;  // 6 once the sixth carriage is in
// STEP and DIR alternate down the right header (skipping TX0 and RX0), switches run down the left one.
const uint8_t STEP_PIN[6] = {23, 21, 18, 17, 4, 15};
const uint8_t DIR_PIN[6] = {22, 19, 5, 16, 2, 13};
const uint8_t HOME_PIN[6] = {27, 33, 26, 14, 32, 25};  // switch pin for each driver, as wired
const bool FLIP[6] = {true, false, true, true, false, false};  // true if a carriage homes away from its switch
const int32_t MAX_STEPS = 9000;
const uint32_t HOME_SPEED = 800;
const int32_t BACKOFF = 100;

FastAccelStepperEngine engine;
FastAccelStepper* m[6];
uint32_t speedHz = 2000, accel = 20000;

enum { IDLE, CLEAR, SEEK };
uint8_t state[6];
uint8_t homed = 0;
char line[40];
uint8_t len = 0;
uint32_t lastReport = 0;

uint32_t lowSince[6];
bool lowNow[6];

// pressed only after reading low for 2 ms straight, so noise spikes don't count
void readSwitches() {
  uint32_t now = micros();
  for (uint8_t i = 0; i < 6; ++i) {
    bool low = digitalRead(HOME_PIN[i]) == LOW;
    if (low && !lowNow[i]) lowSince[i] = now;
    lowNow[i] = low;
  }
}

bool pressed(uint8_t i) { return lowNow[i] && micros() - lowSince[i] >= 2000; }

void startHome(uint8_t i) {
  if (!m[i]) return;
  homed &= ~(1 << i);
  m[i]->setAcceleration(accel);
  if (pressed(i)) {
    m[i]->setCurrentPosition(0);
    m[i]->setSpeedInHz(speedHz);
    m[i]->moveTo(BACKOFF * 3);
    state[i] = CLEAR;
  } else {
    m[i]->setSpeedInHz(HOME_SPEED);
    m[i]->runBackward();
    state[i] = SEEK;
  }
}

void command(char* s) {
  char c = s[0];
  long a = 0, b = 0;
  int n = sscanf(s + 1, "%ld %ld", &a, &b);
  if (c == 'H') {
    for (uint8_t i = 0; i < N; ++i)
      if (n < 1 || i == a) startHome(i);
  } else if (c == 'J' && n == 2 && a >= 0 && a < N && m[a]) {
    state[a] = IDLE;
    m[a]->setSpeedInHz(speedHz);
    int32_t t = m[a]->targetPos() + b;
    m[a]->moveTo(homed >> a & 1 ? constrain(t, 0, MAX_STEPS) : t);  // unhomed jogs have no limits
  } else if (c == 'M' && n == 2 && a >= 0 && a < N && m[a] && (homed >> a & 1)) {
    m[a]->moveTo(constrain(b, 0, MAX_STEPS));
  } else if (c == 'V' && n == 2 && a > 0 && b > 0) {
    speedHz = a;
    accel = b;
    for (uint8_t i = 0; i < N; ++i) {
      if (!m[i] || state[i] == SEEK) continue;
      m[i]->setSpeedInHz(speedHz);
      m[i]->setAcceleration(accel);
      m[i]->applySpeedAcceleration();
    }
  } else {
    Serial.println("ERR");
    return;
  }
  Serial.println("OK");
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 6; ++i) pinMode(HOME_PIN[i], INPUT_PULLUP);  // report every switch, even without a motor
  engine.init();
  for (uint8_t i = 0; i < N; ++i) {
    m[i] = engine.stepperConnectToPin(STEP_PIN[i]);
    if (!m[i]) {
      Serial.printf("ERR no stepper on pin %d\n", STEP_PIN[i]);
      continue;
    }
    m[i]->setDirectionPin(DIR_PIN[i], !FLIP[i]);
    m[i]->setSpeedInHz(speedHz);
    m[i]->setAcceleration(accel);
  }
}

void loop() {
  readSwitches();
  for (uint8_t i = 0; i < N; ++i) {
    if (!m[i]) continue;
    if (state[i] == SEEK && pressed(i)) {
      m[i]->forceStopAndNewPosition(0);
      m[i]->setSpeedInHz(speedHz);
      m[i]->moveTo(BACKOFF);
      state[i] = IDLE;
      homed |= 1 << i;
    } else if (state[i] == CLEAR && !m[i]->isRunning()) {
      startHome(i);
    }
  }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[len] = 0;
      if (len) command(line);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }
  static uint8_t wasRunning = 0;
  uint8_t running = 0;
  for (uint8_t i = 0; i < N; ++i)
    if (m[i] && m[i]->isRunning()) running |= 1 << i;
  bool stopped = wasRunning & ~running;  // report the moment a carriage arrives, not up to 50 ms later
  wasRunning = running;
  uint32_t now = millis();
  if (now - lastReport >= 50 || stopped) {
    lastReport = now;
    uint8_t sw = 0;
    for (uint8_t i = 0; i < 6; ++i)
      if (pressed(i)) sw |= 1 << i;
    Serial.print('F');
    for (uint8_t i = 0; i < 6; ++i) {
      Serial.print(' ');
      Serial.print(i < N && m[i] ? m[i]->getCurrentPosition() : 0);
    }
    Serial.print(' ');
    Serial.print(homed);
    Serial.print(' ');
    Serial.println(sw);
  }
}
