// Diffy pick firmware logic. Hardware access goes through Hal, so main.cpp holds everything
// Arduino-specific.
//
// Mechanism. Two motors drive two belts around a carriage. Turning them opposite ways slides the
// carriage (x, mm from the limit switch). Turning them the same way rotates the pick (phi,
// degrees from straight down). 30T pulleys on GT2 3 mm belt give 90 mm of belt per motor turn.
//
// Serial protocol, one command per line at 115200 baud. Every command except TARGET gets one
// reply line, OK or ERR. Moves also print DONE when they finish, in order.
//   EN 1 | EN 0            hold, or free drive (clears homing and pick zero)
//   HOME                   home the carriage on the switch. Prints HOMED or FAULT home
//   ZERO [phi]             call the current pick angle phi, straight down by default
//   UNZERO                 forget the pick zero, which lifts its soft limits
//   MOVE x phi [speed]     queue a move
//   TARGET x phi           live setpoint, no reply
//   STOP | ESTOP           stop smoothly | drivers off
//   TRAVEL mm              far end of travel
//   SPEED s | LIMITS vx ax vphi aphi | SIGNS sa sb sp
//   STREAM ms              print POSE every ms, 0 stops
//   STATUS
//   UARTCFG baudA addrA baudB addrB | UARTTEST | UARTSCAN A|B | UARTOFF
//   ENCABS                 each driver's single turn encoder angle. OK ENCABS a b, -1 if no answer
//
//   POSE x phi sw en homed zeroed stepsA stepsB encA encB      (enc is "-" without UART)

#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ---------------------------------------------------------------- settings
const float STEPS_PER_REV = 200 * 8;  // 1.8 deg motors, 8 microsteps
const float MM_PER_REV = 30 * 3.0f;   // 30T pulley, 3 mm belt pitch
const float STEPS_PER_MM = STEPS_PER_REV / MM_PER_REV;
const float MM_PER_DEG = MM_PER_REV / 360;  // belt per degree of pick, same 30T pulley
const int8_t MAX_SEG_STEPS = 20;            // 20 kHz step timer, 1 ms segments
const float X_MARGIN = 5, PHI_LIMIT = 42;   // soft limits once homed and zeroed
const float UNREF_SCALE = 0.25f;            // speed before homing and zeroing
const float HOME_FAST = 20, HOME_SLOW = 3, HOME_BACKOFF = 3, HOME_BACKOFF_MAX = 15, HOME_RANGE = 400;
const uint8_t QN = 16;

// ---------------------------------------------------------------- hardware interface
class Hal {
 public:
  virtual void println(const char* s) = 0;
  virtual bool stepRoom() = 0;
  virtual void stepPush(int8_t a, int8_t b) = 0;
  virtual void enable(bool on) = 0;
  virtual bool limitSwitch() = 0;
  virtual uint32_t millis() = 0;
  virtual void uartBegin(uint8_t m, uint32_t baud) = 0;
  virtual void uartWrite(uint8_t m, const uint8_t* b, uint8_t n) = 0;
  virtual int uartRead(uint8_t m) = 0;  // -1 when empty
};

// ---------------------------------------------------------------- text output without printf
struct Line {
  char b[112];
  uint8_t n = 0;
  Line& s(const char* t) {
    while (*t && n < sizeof(b) - 1) b[n++] = *t++;
    b[n] = 0;
    return *this;
  }
  Line& c(char ch) {
    if (n < sizeof(b) - 1) b[n++] = ch;
    b[n] = 0;
    return *this;
  }
  Line& i(long v) {
    char t[12];
    uint8_t k = 0;
    bool neg = v < 0;
    unsigned long u = neg ? -v : v;
    do t[k++] = '0' + u % 10; while (u /= 10);
    if (neg) c('-');
    while (k) c(t[--k]);
    return *this;
  }
  Line& f(float v, uint8_t d = 2) {
    if (v < 0) { c('-'); v = -v; }
    long scale = 1;
    for (uint8_t k = 0; k < d; ++k) scale *= 10;
    long w = lroundf(v * scale);
    i(w / scale);
    if (d) {
      c('.');
      long fr = w % scale;
      for (long p = scale / 10; p; p /= 10) c('0' + (fr / p) % 10);
    }
    return *this;
  }
  Line& hex(uint8_t v) {
    const char* h = "0123456789abcdef";
    return c(h[v >> 4]).c(h[v & 15]);
  }
};

// ---------------------------------------------------------------- one axis of motion
// Chases its goal as fast as the speed and acceleration limits allow, braking in time to stop on it.
struct Axis {
  float pos = 0, vel = 0, goal = 0;
  void step(float vmax, float amax, float dt) {
    float e = goal - pos;
    float want = sqrtf(2 * amax * fabsf(e));
    if (want > vmax) want = vmax;
    if (e < 0) want = -want;
    float dv = want - vel, dvMax = amax * dt;
    if (dv > dvMax) dv = dvMax;
    if (dv < -dvMax) dv = -dvMax;
    float v0 = vel;
    vel += dv;
    pos += 0.5f * (v0 + vel) * dt;
    if (fabsf(goal - pos) <= 2 * dvMax * dt && fabsf(vel) <= 2 * dvMax) {
      pos = goal;
      vel = 0;
    }
  }
  bool settled() const { return pos == goal && vel == 0; }
  void hold() { goal = pos; vel = 0; }
};

// ---------------------------------------------------------------- the robot
class Robot {
 public:
  explicit Robot(Hal& h) : hal_(h) {}

  void begin() {
    hal_.enable(false);
    for (uint8_t m = 0; m < 2; ++m) hal_.uartBegin(m, baud_[m]);
    hal_.println("READY diffy pick");
  }

  void feed(char ch) {
    if (ch == '\n' || ch == '\r') {
      if (inN_) {
        in_[inN_] = 0;
        command(in_);
        inN_ = 0;
      }
    } else if (inN_ < sizeof(in_) - 1) {
      in_[inN_++] = ch;
    }
  }

  void update() {
    uint32_t now = hal_.millis();
    while (now != tick_ && hal_.stepRoom()) {  // one 1 ms segment per tick
      ++tick_;
      readSwitch();
      if (mode_ == HOME) homeTick();
      else limitWatch();
      if (mode_ == QUEUE) queueTick();
      motionTick();
    }
    uartTick(now);
    if (streamMs_ && now - lastStream_ >= streamMs_) {
      lastStream_ = now;
      pose();
    }
  }

  bool homed() const { return homed_; }
  bool zeroed() const { return zeroed_; }

 private:
  enum Mode : uint8_t { IDLE, QUEUE, LIVE, HOME };
  enum Phase : uint8_t { H_RELEASE, H_FAST, H_BACK, H_SLOW, H_PARK };
  struct Move { float x, phi, speed; };

  Hal& hal_;
  char in_[64];
  uint8_t inN_ = 0;
  uint32_t tick_ = 0;

  Axis x_, p_;
  float vx_ = 150, ax_ = 2000, vphi_ = 360, aphi_ = 6000, speed_ = 1, moveSpeed_ = 1, capVx_ = 0;
  float originX_ = 0, originPhi_ = 0, travel_ = 125;
  int8_t sa_ = 1, sb_ = -1, sp_ = -1;
  long stepsA_ = 0, stepsB_ = 0;
  bool enabled_ = false, homed_ = false, zeroed_ = false;
  Mode mode_ = IDLE;
  Move q_[QN];
  uint8_t qHead_ = 0, qTail_ = 0;
  bool moving_ = false;

  Phase phase_ = H_FAST;
  float backoff_ = 0;
  uint8_t sw_ = 0;  // ms the switch has read closed

  uint16_t streamMs_ = 0;
  uint32_t lastStream_ = 0;

  uint32_t baud_[2] = {19200, 19200};
  uint8_t addr_[2] = {0xE0, 0xE1};
  bool uartOk_ = false;
  long enc_[2] = {0, 0};
  uint32_t encT_[2] = {0, 0};
  uint8_t rx_[2][12], rxN_[2] = {0, 0}, pollM_ = 0;
  uint32_t pollT_ = 0;

  // ---------------------------------------------------------------- replies
  void ok(const char* msg = nullptr) {
    Line l;
    l.s("OK");
    if (msg) l.c(' ').s(msg);
    hal_.println(l.b);
  }
  void err(const char* msg) {
    Line l;
    hal_.println(l.s("ERR ").s(msg).b);
  }

  // ---------------------------------------------------------------- commands
  static bool is(const char* a, const char* b) {
    while (*a && *b) {
      char x = *a++, y = *b++;
      if (x >= 'a' && x <= 'z') x -= 32;
      if (x != y) return false;
    }
    return !*a && !*b;
  }

  void command(char* line) {
    char* arg[6];
    uint8_t argc = 0;
    char* cmd = strtok(line, " \t");
    if (!cmd) return;
    while (argc < 6 && (arg[argc] = strtok(nullptr, " \t"))) ++argc;
    float a0 = argc > 0 ? atof(arg[0]) : 0, a1 = argc > 1 ? atof(arg[1]) : 0;

    if (is(cmd, "TARGET")) {
      if (argc < 2 || !enabled_ || mode_ == HOME) return;
      if (mode_ == QUEUE) clearQueue();
      mode_ = LIVE;
      moveSpeed_ = 1;
      setGoal(a0, a1);
      return;
    }
    if (is(cmd, "PING")) return ok("pong");
    if (is(cmd, "STATUS")) return status();
    if (is(cmd, "STREAM")) { streamMs_ = (uint16_t)a0; return ok(); }
    if (is(cmd, "ESTOP")) {
      setEnabled(false);
      hal_.println("FAULT estop");
      return ok();
    }
    if (is(cmd, "STOP")) { stop(); return ok(); }
    if (is(cmd, "EN")) {
      if (mode_ == HOME) return err("homing");
      setEnabled(a0 != 0);
      return ok();
    }
    if (is(cmd, "SPEED")) {
      if (a0 <= 0 || a0 > 1) return err("speed 0 to 1");
      speed_ = a0;
      return ok();
    }
    if (is(cmd, "LIMITS")) {
      if (argc < 4) return err("args");
      vx_ = a0; ax_ = a1; vphi_ = atof(arg[2]); aphi_ = atof(arg[3]);
      return ok();
    }
    if (is(cmd, "TRAVEL")) {
      if (a0 < 10) return err("travel");
      travel_ = a0;
      return ok();
    }
    if (is(cmd, "SIGNS")) {
      if (argc < 3 || busy()) return err("args or busy");
      mode_ = IDLE;
      sa_ = a0 < 0 ? -1 : 1; sb_ = a1 < 0 ? -1 : 1; sp_ = atof(arg[2]) < 0 ? -1 : 1;
      resyncOrigin();
      homed_ = zeroed_ = false;
      return ok();
    }
    if (is(cmd, "UARTCFG")) {
      if (argc < 4) return err("args");
      baud_[0] = atol(arg[0]); addr_[0] = strtol(arg[1], nullptr, 16);
      baud_[1] = atol(arg[2]); addr_[1] = strtol(arg[3], nullptr, 16);
      for (uint8_t m = 0; m < 2; ++m) hal_.uartBegin(m, baud_[m]);
      uartOk_ = false;
      return ok();
    }
    if (is(cmd, "UARTOFF")) { uartOk_ = false; return ok(); }
    if (is(cmd, "UARTTEST")) return uartTest();
    if (is(cmd, "UARTSCAN")) {
      if (argc < 1) return err("args");
      return uartScan((arg[0][0] | 32) == 'b' ? 1 : 0);
    }
    if (is(cmd, "ZERO")) {
      if (!enabled_) return err("drivers off");
      if (busy()) return err("busy");
      mode_ = IDLE;
      float phi = argc > 0 ? a0 : 0;
      originPhi_ += p_.pos - phi;
      p_.pos = p_.goal = phi;
      p_.vel = 0;
      zeroed_ = true;
      return ok();
    }
    if (is(cmd, "UNZERO")) { zeroed_ = false; return ok(); }
    if (is(cmd, "ENCABS")) {
      if (!uartOk_) return err("uart");
      if (busy()) return err("busy");
      long a = encAbs(0), b = encAbs(1);
      Line l;
      return ok(l.s("ENCABS ").i(a).c(' ').i(b).b);
    }
    if (is(cmd, "HOME")) {
      if (!enabled_) return err("drivers off");
      if (busy()) return err("busy");
      homeStart();
      return ok();
    }
    if (is(cmd, "MOVE")) {
      if (argc < 2) return err("args");
      if (!enabled_) return err("drivers off");
      if (mode_ == HOME) return err("homing");
      if ((uint8_t)((qHead_ + 1) % QN) == qTail_) return err("queue full");
      float s = argc > 2 ? atof(arg[2]) : 1;
      q_[qHead_] = {a0, a1, (s > 0 && s <= 1) ? s : 1};
      qHead_ = (qHead_ + 1) % QN;
      mode_ = QUEUE;
      return ok();
    }
    err("unknown");
  }

  void status() {
    Line l;
    l.s("OK h=").i(homed_).s(" z=").i(zeroed_).s(" en=").i(enabled_).s(" x=").f(x_.pos).s(" phi=").f(p_.pos);
    l.s(" sw=").i(sw_ >= 2).s(" ua=").i(uartOk_).s(" travel=").f(travel_, 1);
    l.s(" sa=").i(sa_).s(" sb=").i(sb_).s(" sp=").i(sp_);
    hal_.println(l.b);
  }

  void pose() {
    Line l;
    l.s("POSE ").f(x_.pos).c(' ').f(p_.pos).c(' ').i(sw_ >= 2).c(' ').i(enabled_).c(' ').i(homed_);
    l.c(' ').i(zeroed_).c(' ').i(stepsA_).c(' ').i(stepsB_);
    uint32_t now = hal_.millis();
    for (uint8_t m = 0; m < 2; ++m) {
      l.c(' ');
      if (uartOk_ && now - encT_[m] < 200) l.i(enc_[m]);
      else l.c('-');
    }
    hal_.println(l.b);
  }

  // ---------------------------------------------------------------- motion
  bool settled() const { return x_.settled() && p_.settled(); }
  bool busy() const { return mode_ == QUEUE || mode_ == HOME || (mode_ == LIVE && !settled()); }
  float scale() const { return mode_ == HOME ? 1 : speed_ * moveSpeed_ * ((homed_ && zeroed_) ? 1 : UNREF_SCALE); }

  void setGoal(float x, float phi) {
    if (homed_) x = fminf(fmaxf(x, X_MARGIN), travel_ - X_MARGIN);
    if (zeroed_) phi = fminf(fmaxf(phi, -PHI_LIMIT), PHI_LIMIT);
    x_.goal = x;
    p_.goal = phi;
  }

  void clearQueue() {
    qHead_ = qTail_;
    moving_ = false;
  }

  void stop() {
    float k = scale();
    clearQueue();
    if (mode_ == HOME) homed_ = false;
    mode_ = IDLE;
    capVx_ = 0;
    // brake to the nearest point we can stop at
    x_.goal = x_.pos + x_.vel * fabsf(x_.vel) / (2 * ax_ * k * k);
    p_.goal = p_.pos + p_.vel * fabsf(p_.vel) / (2 * aphi_ * k * k);
  }

  void setEnabled(bool on) {
    if (!on) {
      clearQueue();
      mode_ = IDLE;
      x_.hold();
      p_.hold();
      homed_ = zeroed_ = false;  // anything may move by hand now
    }
    enabled_ = on;
    hal_.enable(on);
  }

  void queueTick() {
    if (moving_ && settled()) {
      moving_ = false;
      hal_.println("DONE");
    }
    if (!moving_) {
      if (qTail_ == qHead_) { mode_ = IDLE; return; }
      Move& m = q_[qTail_];
      qTail_ = (qTail_ + 1) % QN;
      moveSpeed_ = m.speed;
      setGoal(m.x, m.phi);
      moving_ = true;
    }
  }

  void motionTick() {
    if (!enabled_) return;
    float k = scale();
    float vx = vx_ * k;
    if (capVx_ > 0 && vx > capVx_) vx = capVx_;
    x_.step(vx, ax_ * k * k, 0.001f);
    p_.step(vphi_ * k, aphi_ * k * k, 0.001f);
    // pose to motor steps
    float rx = x_.pos + originX_, rp = p_.pos + originPhi_;
    float beltA = rx - sp_ * rp * MM_PER_DEG, beltB = rx + sp_ * rp * MM_PER_DEG;
    long ta = lroundf(sa_ * beltA * STEPS_PER_MM), tb = lroundf(sb_ * beltB * STEPS_PER_MM);
    long da = ta - stepsA_, db = tb - stepsB_;
    if (da > MAX_SEG_STEPS) da = MAX_SEG_STEPS;
    if (da < -MAX_SEG_STEPS) da = -MAX_SEG_STEPS;
    if (db > MAX_SEG_STEPS) db = MAX_SEG_STEPS;
    if (db < -MAX_SEG_STEPS) db = -MAX_SEG_STEPS;
    hal_.stepPush((int8_t)da, (int8_t)db);
    stepsA_ += da;
    stepsB_ += db;
  }

  // keep the motor steps where they are and work out the origin that matches the current pose
  void resyncOrigin() {
    float beltA = sa_ * stepsA_ / STEPS_PER_MM, beltB = sb_ * stepsB_ / STEPS_PER_MM;
    float rx = 0.5f * (beltA + beltB), rp = sp_ * 0.5f * (beltB - beltA) / MM_PER_DEG;
    originX_ = rx - x_.pos;
    originPhi_ = rp - p_.pos;
  }

  // ---------------------------------------------------------------- homing on the limit switch
  void readSwitch() {
    if (hal_.limitSwitch()) {
      if (sw_ < 255) ++sw_;
    } else {
      sw_ = 0;
    }
  }

  void homeFault(const char* why) {
    mode_ = IDLE;
    capVx_ = 0;
    x_.hold();
    Line l;
    hal_.println(l.s("FAULT home ").s(why).b);
  }

  void homeStart() {
    homed_ = false;
    mode_ = HOME;
    capVx_ = HOME_FAST;
    if (sw_ >= 2) {
      phase_ = H_RELEASE;
      x_.goal = x_.pos + 20;
    } else {
      phase_ = H_FAST;
      x_.goal = x_.pos - HOME_RANGE;
    }
  }

  void homeTick() {
    bool pressed = sw_ >= 2;
    switch (phase_) {
      case H_RELEASE:
        if (sw_ == 0) {
          x_.goal = x_.pos + 2;
          phase_ = H_BACK;
          backoff_ = 2;
        } else if (x_.settled()) {
          homeFault("switch still pressed 20 mm away from it");
        }
        break;
      case H_FAST:
        if (pressed) {
          x_.hold();
          backoff_ = HOME_BACKOFF;
          x_.goal = x_.pos + backoff_;
          phase_ = H_BACK;
        } else if (x_.settled()) {
          homeFault("no switch");
        }
        break;
      case H_BACK:
        if (!x_.settled()) break;
        if (pressed) {  // some switches need more travel to reopen
          if (backoff_ >= HOME_BACKOFF_MAX) return homeFault("switch still pressed after backing off 15 mm");
          backoff_ += HOME_BACKOFF;
          x_.goal = x_.pos + HOME_BACKOFF;
          break;
        }
        phase_ = H_SLOW;
        capVx_ = HOME_SLOW;
        x_.goal = x_.pos - backoff_ - 5;
        break;
      case H_SLOW:
        if (pressed) {
          x_.hold();
          originX_ += x_.pos;
          x_.pos = x_.goal = 0;
          homed_ = true;
          capVx_ = HOME_FAST;
          x_.goal = X_MARGIN;
          phase_ = H_PARK;
        } else if (x_.settled()) {
          homeFault("no switch");
        }
        break;
      case H_PARK:
        if (x_.settled()) {
          mode_ = IDLE;
          capVx_ = 0;
          Line l;
          hal_.println(l.s("HOMED ").f(travel_, 1).b);
        }
        break;
    }
  }

  void limitWatch() {
    if (sw_ < 2 || x_.vel >= 0) return;  // only while driving into the switch
    stop();
    x_.hold();
    homed_ = false;
    hal_.println("FAULT limit switch hit, home again");
  }

  // ---------------------------------------------------------------- SERVO42C UART
  // Requests are {addr, cmd, checksum}. Replies start with addr and end with a checksum,
  // the low byte of the sum of every other byte.
  void request(uint8_t m, uint8_t addr, uint8_t cmd) {
    uint8_t f[3] = {addr, cmd, (uint8_t)(addr + cmd)};
    rxN_[m] = 0;
    while (hal_.uartRead(m) >= 0) {}
    hal_.uartWrite(m, f, 3);
  }

  // Finds a reply of len bytes from addr anywhere in buf. Skips an echo of the request.
  static int findFrame(const uint8_t* buf, uint8_t n, uint8_t addr, uint8_t len, uint8_t cmd) {
    for (uint8_t s = 0; s + len <= n; ++s) {
      if (buf[s] != addr) continue;
      if (s + 2 < n && buf[s + 1] == cmd && buf[s + 2] == (uint8_t)(addr + cmd)) continue;  // echo
      uint8_t sum = 0;
      for (uint8_t k = 0; k < len - 1; ++k) sum += buf[s + k];
      if (sum == buf[s + len - 1]) return s;
    }
    return -1;
  }

  // Blocking query. 0 ok, 1 no reply, 2 garbled. Only used by the test and scan.
  uint8_t query(uint8_t m, uint8_t addr, uint8_t cmd, uint8_t len, uint8_t* out, uint8_t& n) {
    request(m, addr, cmd);
    n = 0;
    uint32_t t0 = hal_.millis();
    while (hal_.millis() - t0 < 30) {
      int c = hal_.uartRead(m);
      if (c >= 0 && n < 12) out[n++] = (uint8_t)c;
      int s = findFrame(out, n, addr, len, cmd);
      if (s >= 0) {
        memmove(out, out + s, len);
        return 0;
      }
    }
    return n ? 2 : 1;
  }

  void uartTest() {
    bool pass = true;
    for (uint8_t m = 0; m < 2; ++m) {
      uint8_t good = 0, none = 0, bad = 0, raw[12], n, en = 0, last[12], lastN = 0;
      for (uint8_t k = 0; k < 10; ++k) {
        uint8_t r = query(m, addr_[m], 0x3A, 3, raw, n);  // enable status, replies 1 or 2
        if (r == 0 && (raw[1] == 1 || raw[1] == 2)) { ++good; en = raw[1]; }
        else if (r == 1) ++none;
        else { ++bad; memcpy(last, raw, n); lastN = n; }
      }
      if (good < 9) pass = false;
      Line l;
      l.s("UARTTEST ").c('A' + m).s(" ok=").i(good).s("/10 none=").i(none).s(" bad=").i(bad);
      l.s(" en=").i(en);
      if (lastN) {
        l.s(" raw=");
        for (uint8_t k = 0; k < lastN; ++k) l.hex(last[k]).c(k + 1 < lastN ? '.' : ' ');
      }
      hal_.println(l.b);
    }
    uartOk_ = pass;
    ok(pass ? "PASS" : "FAIL");
  }

  void uartScan(uint8_t m) {
    const uint32_t bauds[] = {9600, 19200, 25000, 38400, 57600, 115200};
    uint8_t found = 0, raw[12], n;
    for (uint32_t b : bauds) {
      hal_.uartBegin(m, b);
      for (uint8_t a = 0xE0; a <= 0xE9; ++a) {
        if (query(m, a, 0x3A, 3, raw, n) == 0 && (raw[1] == 1 || raw[1] == 2)) {
          Line l;
          hal_.println(l.s("UARTSCAN ").c('A' + m).s(" baud=").i(b).s(" addr=").hex(a).b);
          ++found;
        }
      }
    }
    hal_.uartBegin(m, baud_[m]);
    uartOk_ = false;
    Line l;
    ok(l.s("found=").i(found).b);
  }

  // Single turn encoder angle (0x30), which survives a power cycle. Older driver firmware replies
  // addr, value, checksum. Newer puts a 4 byte turn count before the value. Two reads must agree.
  long encAbs(uint8_t m) {
    uint8_t raw[12], n;
    long prev = -1;
    for (uint8_t k = 0; k < 6; ++k) {
      uint32_t t0 = hal_.millis();
      while (hal_.millis() - t0 < 25) hal_.uartRead(m);  // let a background reply finish
      long v = -1;
      if (query(m, addr_[m], 0x30, 8, raw, n) == 0) v = (long)raw[5] << 8 | raw[6];
      else if (query(m, addr_[m], 0x30, 4, raw, n) == 0) v = (long)raw[1] << 8 | raw[2];
      if (v < 0) continue;
      long d = (v - prev) & 0xFFFF;
      if (prev >= 0 && (d < 64 || d > 0xFFFF - 64)) return v;
      prev = v;
    }
    return -1;
  }

  // Background shaft angle reads (0x36, int32 counts, 65536 per turn), one driver every 10 ms
  void uartTick(uint32_t now) {
    if (!uartOk_) return;
    uint8_t m = pollM_;
    int c;
    while ((c = hal_.uartRead(m)) >= 0)
      if (rxN_[m] < sizeof(rx_[m])) rx_[m][rxN_[m]++] = (uint8_t)c;
    int s = findFrame(rx_[m], rxN_[m], addr_[m], 6, 0x36);
    if (s >= 0) {
      const uint8_t* f = rx_[m] + s;
      enc_[m] = (int32_t)((uint32_t)f[1] << 24 | (uint32_t)f[2] << 16 | (uint32_t)f[3] << 8 | f[4]);
      encT_[m] = now;
      rxN_[m] = 0;
    }
    if (now - pollT_ >= 10) {
      pollT_ = now;
      pollM_ ^= 1;
      request(pollM_, addr_[pollM_], 0x36);
    }
  }
};
