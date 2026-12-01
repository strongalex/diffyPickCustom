// Arduino Mega with a CNC shield.
//   D2 STEP A (X), D5 DIR A, D3 STEP B (Y), D6 DIR B, D8 EN for both drivers (low enables)
//   D9 limit switch to GND at the x = 0 end, normally open
//   Serial1 (TX1 18, RX1 19) to driver A's UART, Serial2 (TX2 16, RX2 17) to driver B's
#include <Arduino.h>
#include <util/delay.h>
#include "robot.h"

const uint8_t PIN_EN = 8, PIN_LIMIT = 9;
const uint8_t TICKS = 20;  // step timer ticks per 1 ms segment, so 20 kHz

#define STEP_A _BV(PE4)  // D2
#define STEP_B _BV(PE5)  // D3
#define DIR_A _BV(PE3)   // D5
#define DIR_B _BV(PH3)   // D6

// Segments waiting for the step timer
const uint8_t RING = 8;
volatile int8_t ringA[RING], ringB[RING];
volatile uint8_t head = 0, tail = 0;

ISR(TIMER1_COMPA_vect) {  // spreads each segment's steps evenly over its 20 ticks
  static uint8_t tick = TICKS, nA = 0, nB = 0, accA = 0, accB = 0;
  if (tick >= TICKS) {
    tick = 0;
    nA = nB = 0;
    if (tail != head) {
      int8_t a = ringA[tail], b = ringB[tail];
      tail = (tail + 1) & (RING - 1);
      bool flip = false;
      if (a > 0 && !(PORTE & DIR_A)) { PORTE |= DIR_A; flip = true; }
      if (a < 0 && (PORTE & DIR_A)) { PORTE &= ~DIR_A; flip = true; }
      if (b > 0 && !(PORTH & DIR_B)) { PORTH |= DIR_B; flip = true; }
      if (b < 0 && (PORTH & DIR_B)) { PORTH &= ~DIR_B; flip = true; }
      nA = a < 0 ? -a : a;
      nB = b < 0 ? -b : b;
      if (flip) _delay_us(2);  // DIR setup time
    }
  }
  uint8_t mask = 0;
  if ((accA += nA) >= TICKS) { accA -= TICKS; mask |= STEP_A; }
  if ((accB += nB) >= TICKS) { accB -= TICKS; mask |= STEP_B; }
  if (mask) {
    PORTE |= mask;
    _delay_us(3);
    PORTE &= ~mask;
  }
  ++tick;
}

class MegaHal : public Hal {
 public:
  void println(const char* s) override { Serial.println(s); }
  bool stepRoom() override { return (uint8_t)((head + 1) & (RING - 1)) != tail; }
  void stepPush(int8_t a, int8_t b) override {
    ringA[head] = a;
    ringB[head] = b;
    head = (head + 1) & (RING - 1);
  }
  void enable(bool on) override { digitalWrite(PIN_EN, on ? LOW : HIGH); }
  bool limitSwitch() override { return digitalRead(PIN_LIMIT) == LOW; }
  uint32_t millis() override { return ::millis(); }
  void uartBegin(uint8_t m, uint32_t baud) override { port(m).begin(baud); }
  void uartWrite(uint8_t m, const uint8_t* b, uint8_t n) override { port(m).write(b, n); }
  int uartRead(uint8_t m) override { return port(m).read(); }

 private:
  HardwareSerial& port(uint8_t m) { return m ? Serial2 : Serial1; }
};

MegaHal hal;
Robot robot(hal);

void setup() {
  pinMode(PIN_EN, OUTPUT);
  pinMode(PIN_LIMIT, INPUT_PULLUP);
  DDRE |= STEP_A | STEP_B | DIR_A;
  DDRH |= DIR_B;
  Serial.begin(115200);
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS10);  // CTC, no prescaler
  OCR1A = F_CPU / (1000UL * TICKS) - 1;
  TIMSK1 = _BV(OCIE1A);
  interrupts();
  robot.begin();
}

void loop() {
  while (Serial.available()) robot.feed((char)Serial.read());
  robot.update();
}
