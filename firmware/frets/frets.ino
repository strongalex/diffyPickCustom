// Fret carriages on an Uno. TMC2209 STEP/DIR at 1/8 step, EN tied low on the board.
// Each carriage has its own home switch to GND on A0..A5.
// Serial 115200, one command per line:
//   H [i]        home all, or carriage i
//   M i steps    move to an absolute position
//   J i steps    move by an offset, allowed before homing
//   V speed acc  max speed (steps/s) and acceleration (steps/s^2)
// Motion: AccelStepper only generates pulses (runSpeed). The accel ramp is computed here
// every ~1 ms for all carriages, so every carriage can step on every loop pass.
// Reports "F p0 .. p5 homedmask switchmask" every 50 ms (unused carriages read 0).
#include <AccelStepper.h>

const uint8_t N = 5;  // 6 once the sixth carriage is in
const uint8_t HOME_PIN[6] = {A1, A4, A0, A2, A3, A5};  // switch pin for each driver, as wired
const bool FLIP[6] = {true, false, true, true, false, false};  // true if a carriage homes away from its switch
const long MAX_STEPS = 9000;
const float HOME_SPEED = 800;
const long BACKOFF = 100;

// Steps go straight to the port registers. digitalWrite is slow enough that six motors share too little CPU.
volatile uint8_t* stepPort[6];
volatile uint8_t* dirPort[6];
uint8_t stepMask[6], dirMask[6];

void pulse(uint8_t i, bool fwd) {
  if (fwd != FLIP[i]) *dirPort[i] |= dirMask[i];
  else *dirPort[i] &= ~dirMask[i];
  *stepPort[i] |= stepMask[i];
  delayMicroseconds(2);
  *stepPort[i] &= ~stepMask[i];
}

template <uint8_t I> void fwd() { pulse(I, true); }
template <uint8_t I> void bwd() { pulse(I, false); }

AccelStepper m[6] = {AccelStepper(fwd<0>, bwd<0>), AccelStepper(fwd<1>, bwd<1>), AccelStepper(fwd<2>, bwd<2>),
                     AccelStepper(fwd<3>, bwd<3>), AccelStepper(fwd<4>, bwd<4>), AccelStepper(fwd<5>, bwd<5>)};

// Own trapezoid ramp: AccelStepper::run() redoes float/sqrt math on every step, which caps the
// loop at a few kHz total. Here the ramp is updated every ~1 ms and runSpeed() just times pulses.
float vel[6];            // current signed speed, steps/s
float maxV = 2000;       // steps/s
float accel = 20000;     // steps/s^2

enum { IDLE, CLEAR, SEEK };
uint8_t state[6];
uint8_t homed = 0;
char line[40];
uint8_t len = 0;
uint32_t lastReport = 0;

uint32_t lowSince[6];
bool lowNow[6];

// pressed only after reading low for 2 ms straight, so noise spikes don't count
// A0..A5 are PC0..PC5 on the Uno, so one PINC read covers all six switches.
void readSwitches() {
  uint32_t now = micros();
  uint8_t pins = PINC;
  for (uint8_t i = 0; i < 6; ++i) {
    bool low = !((pins >> (HOME_PIN[i] - A0)) & 1);
    if (low && !lowNow[i]) lowSince[i] = now;
    lowNow[i] = low;
  }
}

bool pressed(uint8_t i) { return lowNow[i] && micros() - lowSince[i] >= 2000; }

void startHome(uint8_t i) {
  homed &= ~(1 << i);
  vel[i] = 0;
  if (pressed(i)) {
    m[i].setCurrentPosition(0);
    m[i].moveTo(BACKOFF * 3);
    state[i] = CLEAR;
  } else {
    m[i].setSpeed(-HOME_SPEED);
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
  } else if (c == 'J' && n == 2 && a >= 0 && a < N) {
    long t = m[a].targetPosition() + b;
    m[a].moveTo(homed >> a & 1 ? constrain(t, 0, MAX_STEPS) : t);  // unhomed jogs have no limits
    state[a] = IDLE;
  } else if (c == 'M' && n == 2 && a >= 0 && a < N && (homed >> a & 1)) {
    m[a].moveTo(constrain(b, 0, MAX_STEPS));
  } else if (c == 'V' && n == 2 && a > 0 && b > 0) {
    maxV = a;
    accel = b;
    for (uint8_t i = 0; i < N; ++i) m[i].setMaxSpeed(max((float)a, HOME_SPEED));  // setSpeed() clamps to this
  } else {
    Serial.println("ERR");
    return;
  }
  Serial.println("OK");
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 6; ++i) pinMode(HOME_PIN[i], INPUT_PULLUP);  // report every switch, even without a motor
  for (uint8_t i = 0; i < N; ++i) {
    uint8_t sp = 2 + 2 * i, dp = 3 + 2 * i;
    pinMode(sp, OUTPUT);
    pinMode(dp, OUTPUT);
    stepPort[i] = portOutputRegister(digitalPinToPort(sp));
    dirPort[i] = portOutputRegister(digitalPinToPort(dp));
    stepMask[i] = digitalPinToBitMask(sp);
    dirMask[i] = digitalPinToBitMask(dp);
    m[i].setMaxSpeed(max(maxV, HOME_SPEED));
  }
}

// Update every carriage's speed toward the trapezoid profile for its remaining distance.
void rampStep(float dt) {
  float dv = accel * dt;
  float v0 = sqrt(2.0f * accel);  // speed of the first step from rest, like AccelStepper
  for (uint8_t i = 0; i < N; ++i) {
    if (state[i] == SEEK) continue;  // homing sets its own constant speed
    long d = m[i].distanceToGo();
    float want = 0;
    if (d != 0) {
      // fastest speed that can still stop in time; 0.9 margin so the ramp-down never overshoots the target
      want = sqrt(1.8f * accel * (float)(d < 0 ? -d : d));
      if (want > maxV) want = maxV;
      if (d < 0) want = -want;
    } else {
      vel[i] = 0;
    }
    if (vel[i] == 0 && want != 0) {  // kick off from rest at the one-step speed
      vel[i] = want > 0 ? min(want, v0) : max(want, -v0);
    } else if (vel[i] < want - dv) {
      vel[i] += dv;
    } else if (vel[i] > want + dv) {
      vel[i] -= dv;
    } else {
      vel[i] = want;
    }
    m[i].setSpeed(vel[i]);
  }
}

void loop() {
  static uint32_t lastRead = 0;
  if (micros() - lastRead >= 500) {  // switches every 0.5 ms leaves the loop free for stepping
    lastRead = micros();
    readSwitches();
  }
  static uint32_t lastRamp = 0;
  uint32_t t = micros();
  if (t - lastRamp >= 1000) {  // ramp math ~1 kHz, pulses at full loop rate
    float dt = (t - lastRamp) * 1e-6f;
    if (dt > 0.005f) dt = 0.005f;  // after a long stall, don't take a giant speed step
    lastRamp = t;
    rampStep(dt);
  }
  for (uint8_t i = 0; i < N; ++i) {
    if (state[i] == SEEK) {
      if (pressed(i)) {
        m[i].setCurrentPosition(0);
        vel[i] = 0;
        m[i].setSpeed(0);
        m[i].moveTo(BACKOFF);
        state[i] = IDLE;
        homed |= 1 << i;
      } else {
        m[i].runSpeed();
      }
    } else {
      m[i].runSpeed();
      if (m[i].distanceToGo() == 0) {  // arrived: stop pulses now, don't wait for the next ramp update
        vel[i] = 0;
        m[i].setSpeed(0);
        if (state[i] == CLEAR) startHome(i);
      }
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
  uint32_t now = millis();
  if (now - lastReport >= 50) {
    lastReport = now;
    Serial.print('F');
    for (uint8_t i = 0; i < 6; ++i) {
      Serial.print(' ');
      Serial.print(i < N ? m[i].currentPosition() : 0);
    }
    uint8_t sw = 0;
    for (uint8_t i = 0; i < 6; ++i)
      if (pressed(i)) sw |= 1 << i;
    Serial.print(' ');
    Serial.print(homed);
    Serial.print(' ');
    Serial.println(sw);
  }
}
