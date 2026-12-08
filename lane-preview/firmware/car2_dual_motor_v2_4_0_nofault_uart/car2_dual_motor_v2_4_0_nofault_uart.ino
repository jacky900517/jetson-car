/*
 * Car 2 v2.4.0-DUAL NOFAULT, from v2.3.0-DUAL NOFAULT (2026-11-05):
 * - Right steering limit 115 -> 124 deg. Straight ahead needs turn +10..+16
 *   (servo ~69.7 deg), so full right was only ~45 deg from straight against
 *   ~55 deg for full left (15 deg); 124 is the mirror of the left limit. The
 *   right half of the command range is now 59/127 deg per unit (left: 50/127).
 * - The left/right differential applies only while driving forward. Braking
 *   by reverse PWM no longer gives the outer wheel the larger reverse duty
 *   (which pushed the car wide when braking in a turn).
 * - Identity CAR2-UART,1,2.4.0-DUAL (the Jetson host accepts 2.3.0 and 2.4.0).
 * NOFAULT: reason 8 (HardwareFault) is removed. PCA9685/I2C failures never lock
 * the controller; failed writes are retried and a missing PCA is re-probed.
 * Wired Jetson control: Serial D0/RX, D1/TX, 115200 8N1, 3.3 V logic.
 * BLE Serial3 and Jetson UART have exclusive control; direction buttons are unused.
 * Physical START (A1) and ESTOP (D10) are unused, regardless of their levels.
 * A new source handshake arms after neutral input; stops require reconnection.
 * Ramping and motor/servo calibration remain. UART M may add a left/right
 * differential percentage (0 for BLE and for 7-field packets).
 * See README.md for the C2-UART/1 protocol and flashing instructions.
 */
#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BM7701-00-1.h"

// Explicit declarations keep Arduino sketch preprocessing out of the embedded namespace.
namespace Car2 { struct Input; }
void cutMotorEnables();
void isrEncA();
void isrEncB();
bool hasInterrupt(int pin);
void setupEncoders();
Car2::Input readButtons();
bool setPCA(uint8_t channel, uint16_t on, uint16_t off);
bool setDirection(uint8_t in1, uint8_t in2, int dir, bool inverted);
int steeringAngle();
void applyOutputs();
void pollUART();
void sendStatus(uint32_t now);
bool initBLE();
void handleBLEFrame(uint32_t now);
void pollBLE();
void sendBLEStatus(uint32_t now);
void setup();
void loop();

// BEGIN EMBEDDED CONTROL CORE
#include <stdint.h>

// Hardware-independent logic: shared by the sketch and host regression tests.
namespace Car2 {
enum class State : uint8_t { Locked = 0, WaitNeutral = 1, Ready = 2 };
enum class Source : uint8_t { None = 0, UART = 1, BLE = 2 };
enum class Reason : uint8_t {
  Boot = 0, None = 1, RemoteStop = 3, Disconnected = 4,
  Timeout = 5, SourceChanged = 6, LoopStall = 7
  // Protocol reason values 2, 8 and 9 are reserved (former switches / HardwareFault).
};
struct Input {
  int dir = 0;
  int speed = 0;
  int turn = 0; // -127...127; converted to servo angle by the hardware layer.
  int diff = 0; // 0...100 % of speed shifted from inner to outer wheel at full turn.
  bool neutral = true;
};
inline int bounded(int n, int lo, int hi);
inline int magnitude(int n);
inline Input decode(uint8_t throttle, uint8_t steer, uint8_t diff = 0);
inline int approach(int current, int target, int step);

inline int bounded(int n, int lo, int hi) { return n < lo ? lo : (n > hi ? hi : n); }
inline int magnitude(int n) { return n < 0 ? -n : n; }
inline Input decode(uint8_t throttle, uint8_t steer, uint8_t diff) {
  Input in;
  in.diff = diff > 100 ? 100 : diff;
  const int t = bounded(int(throttle) - 128, -127, 127);
  const int s = bounded(int(steer) - 128, -127, 127);
  if (magnitude(t) > 6) {
    in.dir = t > 0 ? 1 : -1;
    in.speed = magnitude(t) * 255 / 127;
  }
  if (magnitude(s) > 6) in.turn = s;
  in.neutral = in.dir == 0 && in.turn == 0;
  return in;
}
inline int approach(int current, int target, int step) {
  return current < target ? (current + step < target ? current + step : target)
                          : (current - step > target ? current - step : target);
}

class Controller {
public:
  State state = State::Locked;
  Reason reason = Reason::Boot;
  bool connected = false;
  Source source = Source::None;
  int dir = 0, speed = 0, turn = 0, diff = 0;
  static const uint32_t timeoutMs = 300;
  static const uint32_t neutralMs = 300;

  void lock(Reason why) {
    state = State::Locked;
    reason = why;
    dir = speed = turn = diff = 0;
    input = Input();
    neutralTracking = false;
    fresh = false;
  }
  void setConnection(bool value, uint32_t now) {
    if (connected == value) return;
    connected = value;
    lock(value ? Reason::SourceChanged : Reason::Disconnected);
    lastPacket = now;
  }
  bool claim(Source value, uint32_t now) {
    if (source != Source::None && source != value) return false;
    source = value;
    setConnection(true, now);
    lock(Reason::SourceChanged);
    arm(now);
    return true;
  }
  void release(Source value) {
    if (source != value) return;
    source = Source::None;
    connected = false;
    lock(Reason::Disconnected);
  }
  void arm(uint32_t now) {
    if (state != State::Locked) return;
    lock(Reason::None);
    state = State::WaitNeutral;
    lastPacket = lastRamp = now;
    // Require NEW neutral samples after an explicit source handshake.
  }
  void receiveMove(uint8_t throttle, uint8_t steer, uint32_t now, uint8_t diffPct = 0) {
    if (!connected) return;
    checkTimeout(now); // A late packet must not hide a lost heartbeat.
    lastPacket = now;
    fresh = true;
    accept(decode(throttle, steer, diffPct), now);
  }
  void localInput(const Input &value, uint32_t now) {
    if (!connected) accept(value, now);
  }
  void checkTimeout(uint32_t now) {
    if (connected && uint32_t(now - lastPacket) > timeoutMs) {
      // Release stale ownership, but never rearm from ordinary movement packets.
      source = Source::None;
      connected = false;
      if (state != State::Locked)
      lock(Reason::Timeout);
    }
  }
  void checkLoop(uint32_t now) {
    if (loopSeen && state != State::Locked && uint32_t(now - lastLoop) > 200)
      lock(Reason::LoopStall);
    lastLoop = now;
    loopSeen = true;
    checkTimeout(now);
  }
  void tick(uint32_t now) {
    checkTimeout(now);
    if (state != State::Ready) { dir = speed = turn = diff = 0; return; }
    turn = input.turn;
    diff = input.diff;
    if (uint32_t(now - lastRamp) < 20) return;
    lastRamp = now; // Never catch up with a burst of overdue steps.
    if (input.dir == 0) {
      speed = approach(speed, 0, 3);
    } else if (dir != 0 && dir != input.dir && speed > 0) {
      speed = approach(speed, 0, 20);
    } else {
      dir = input.dir;
      speed = approach(speed, bounded(input.speed, 0, 255), 10);
    }
    if (speed == 0) dir = 0; // Opposite direction can only start on a later tick.
  }
private:
  Input input;
  bool fresh = false, neutralTracking = false, loopSeen = false;
  uint32_t lastPacket = 0, neutralSince = 0, lastRamp = 0, lastLoop = 0;
  void accept(const Input &value, uint32_t now) {
    if (state == State::Locked) return;
    if (state == State::WaitNeutral) {
      if (!value.neutral || (connected && !fresh)) { neutralTracking = false; return; }
      if (!neutralTracking) { neutralTracking = true; neutralSince = now; }
      if (uint32_t(now - neutralSince) >= neutralMs) {
        state = State::Ready;
        reason = Reason::None;
        input = Input();
        lastRamp = now;
      }
      return;
    }
    input = value;
  }
};

// C2-UART/1: @C2,1,TYPE,session,seq,throttle,steer[,diff]*CRC16\n
// diff (0-100) is optional and only valid on M packets.
// CRC16-CCITT-FALSE over the ASCII body (excluding @, *, CRC and newline).
inline uint16_t crc16(const char *p, size_t size);
inline uint16_t crc16(const char *p, size_t size) {
  uint16_t crc = 0xFFFF;
  while (size--) {
    crc ^= uint16_t(uint8_t(*p++)) << 8;
    for (uint8_t i = 0; i < 8; ++i)
      crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
  }
  return crc;
}
struct Command {
  char type = 0;
  uint32_t session = 0;
  uint16_t seq = 0;
  uint8_t throttle = 128, steer = 128, diff = 0;
};
class UARTParser {
public:
  Command command;
  bool push(uint8_t c, uint32_t now) {
    if (used && uint32_t(now - lastByte) > 50) reset();
    lastByte = now;
    if (c == '@') { used = 1; buffer[0] = '@'; return false; }
    if (!used) return false;
    if (c == '\n') {
      buffer[used] = 0;
      bool ok = parse(); reset(); return ok;
    }
    if (c < 32 || c > 126 || used >= sizeof(buffer) - 1) { reset(); return false; }
    buffer[used++] = char(c);
    return false;
  }
  void reset() { used = 0; }
private:
  char buffer[80] = {};
  size_t used = 0;
  uint32_t lastByte = 0;
  static bool number(const char *text, uint32_t maximum, uint32_t &out) {
    if (!*text) return false;
    out = 0;
    for (; *text; ++text) {
      if (*text < '0' || *text > '9') return false;
      uint32_t digit = uint32_t(*text - '0');
      if (out > maximum / 10 || (out == maximum / 10 && digit > maximum % 10)) return false;
      out = out * 10 + digit;
    }
    return true;
  }
  bool parse() {
    char *star = strchr(buffer, '*');
    if (!star || strlen(star + 1) != 4) return false;
    uint16_t expected = 0;
    for (const char *p = star + 1; *p; ++p) {
      int digit = *p >= '0' && *p <= '9' ? *p-'0' : (*p >= 'A' && *p <= 'F' ? *p-'A'+10 : -1);
      if (digit < 0) return false;
      expected = uint16_t((expected << 4) | digit);
    }
    if (crc16(buffer + 1, size_t(star-buffer-1)) != expected) return false;
    *star = 0;
    char *fields[8]; fields[0] = buffer + 1;
    int count = 1;
    for (char *p = buffer + 1; *p; ++p) {
      if (*p == ',') { if (count == 8) return false; *p = 0; fields[count++] = p+1; }
    }
    if ((count != 7 && count != 8) || strcmp(fields[0], "C2") || strcmp(fields[1], "1") || strlen(fields[2]) != 1) return false;
    char type = fields[2][0];
    if (type != 'H' && type != 'M' && type != 'S' && type != 'Q' && type != 'D') return false;
    uint32_t session, seq, throttle, steer;
    if (!number(fields[3], UINT32_MAX, session) || session == 0 ||
        !number(fields[4], 65535, seq) || !number(fields[5], 255, throttle) ||
        !number(fields[6], 255, steer)) return false;
    if (type != 'M' && (throttle != 128 || steer != 128)) return false;
    uint32_t diff = 0;
    if (count == 8 && (type != 'M' || !number(fields[7], 100, diff))) return false;
    if (type == 'H' && seq != 0) return false;
    command.type = type; command.session = session; command.seq = uint16_t(seq);
    command.throttle = uint8_t(throttle); command.steer = uint8_t(steer);
    command.diff = uint8_t(diff);
    return true;
  }
};
// UART session validation; Controller enforces exclusive source ownership.
class UARTSession {
public:
  uint32_t id = 0;
  uint16_t seq = 0;
  bool accept(const Command &c, Controller &drive, uint32_t now) {
    if (c.type == 'S') { drive.lock(Reason::RemoteStop); return true; }
    if (c.type == 'Q') return true; // Query never renews the movement watchdog.
    if (c.type == 'D') {
      if (!id || c.session != id) return false;
      drive.release(Source::UART);
      id = 0; seq = 0;
      return true;
    }
    if (c.type == 'H') {
      if (id != c.session) {
        if (!drive.claim(Source::UART, now)) return false;
        id = c.session; seq = 0;
      }
      return drive.source == Source::UART;
    }
    if (!id || c.session != id || drive.source != Source::UART) return false;
    uint16_t delta = uint16_t(c.seq - seq);
    if (delta == 0 || delta >= 32768) return false;
    seq = c.seq;
    drive.receiveMove(c.throttle, c.steer, now, c.diff);
    return true;
  }
};
// BM7701 0x78 events, parsed incrementally without waiting for missing bytes.
class BLEParser {
public:
  uint8_t data[255] = {}, length = 0;
  bool push(uint8_t byte, uint32_t now) {
    if (stage && uint32_t(now - lastByte) > 30) reset();
    lastByte = now;
    if (stage == 0) { if (byte == 0x78) stage = 1; return false; }
    if (stage == 1) {
      length = byte; used = 0;
      if (length < 3) { reset(); return false; }
      stage = 2; return false;
    }
    data[used++] = byte;
    if (used == length) { stage = 0; return true; }
    return false;
  }
  void reset() { stage = 0; used = 0; length = 0; }
private:
  uint8_t stage = 0;
  uint16_t used = 0;
  uint32_t lastByte = 0;
};
} // namespace Car2
// END EMBEDDED CONTROL CORE


#if !defined(ARDUINO_BM53A367A)
#error Select BM53A367A (BMduino-UNO HT32F52367), FQBN HT32:HT32:BM53A367A.
#endif

#define FW_VERSION "2.4.0-DUAL"
// Preserve the supplied v1.9 hardware calibration. Verify with wheels raised.
#define PWM_INVERT        1
#define PWM_OUT_MAX       240
#define MOTOR_A_INVERT    1
#define MOTOR_B_INVERT    1
// Which motor drives the LEFT rear wheel. Verify with wheels raised: during a
// right turn with differential on, the left wheel must spin faster.
#define MOTOR_A_IS_LEFT   1
#define STEER_INVERT      0
#define SERVO_CENTER_DEG  65
#define SERVO_LEFT_DEG    15
#define SERVO_RIGHT_DEG   124   // v2.3.0: 115. Check with wheels raised: no buzzing at full right.
#define PCA_CALIBRATE_OSC 0
#define PCA_OSC_HZ        25880000UL

const int MOTOR_A_PWM_PIN = 8, MOTOR_B_PWM_PIN = 9;
const int ENC_A_PA = 2, ENC_A_PB = 3, ENC_B_PA = 5, ENC_B_PB = 6;
const int BTN_FORWARD = 11, BTN_BACKWARD = 4, BTN_LEFT = 12, BTN_RIGHT = 13;
const int PIN_WORK_LIGHT = A0;
const uint8_t SERVO_CH = 0, A_IN1 = 1, A_IN2 = 2, B_IN1 = 3, B_IN2 = 4;
const int PWM_OFF = PWM_INVERT ? HIGH : LOW;
static_assert(PWM_OUT_MAX > 0 && PWM_OUT_MAX < 255, "PWM limit must avoid full duty");
static_assert(SERVO_LEFT_DEG >= 0 && SERVO_RIGHT_DEG <= 180 &&
              SERVO_LEFT_DEG < SERVO_CENTER_DEG && SERVO_CENTER_DEG < SERVO_RIGHT_DEG,
              "Invalid servo range");

Adafruit_PWMServoDriver pwm(0x40, Wire1);
Car2::Controller control;
Car2::UARTParser parser;
Car2::UARTSession uartSession;
BM7701_00_1 ble(&Serial3);
Car2::BLEParser bleParser;
bool bleOK = false, bleConnected = false, bleHandshakeSeen = false, bleStatusRequested = false;
uint32_t lastBLEStatus = 0;
bool pcaOK = false;
bool encPollA = false, encPollB = false;
volatile uint32_t encCountA = 0, encCountB = 0; // modulo 2^32, no signed overflow
volatile uint8_t encStateA = 0, encStateB = 0;
const int8_t QDEC[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
int lastDir = -99, lastSpeedA = -1, lastSpeedB = -1, lastAngle = -1;
uint32_t lastStatus = 0, lastPCAProbe = 0;
bool statusRequested = false, identityRequested = false;

// HT32 pinMode(OUTPUT) switches the pin mux from PWM to GPIO. Set the output
// latch FIRST so the resulting level disables the low-active driver.
// This is bounded GPIO work, independent of I2C and serial output.
void cutMotorEnables() {
  digitalWrite(MOTOR_A_PWM_PIN, PWM_OFF); pinMode(MOTOR_A_PWM_PIN, OUTPUT);
  digitalWrite(MOTOR_B_PWM_PIN, PWM_OFF); pinMode(MOTOR_B_PWM_PIN, OUTPUT);
}
void isrEncA() {
  uint8_t s = (digitalRead(ENC_A_PA) << 1) | digitalRead(ENC_A_PB);
  encCountA += QDEC[(encStateA << 2) | s]; encStateA = s;
}
void isrEncB() {
  uint8_t s = (digitalRead(ENC_B_PA) << 1) | digitalRead(ENC_B_PB);
  encCountB += QDEC[(encStateB << 2) | s]; encStateB = s;
}
bool hasInterrupt(int pin) {
  const int irq = digitalPinToInterrupt(pin);
  return irq >= 0 && irq < int(NUM_INT);
}
void setupEncoders() {
  pinMode(ENC_A_PA, INPUT_PULLUP); pinMode(ENC_A_PB, INPUT_PULLUP);
  pinMode(ENC_B_PA, INPUT_PULLUP); pinMode(ENC_B_PB, INPUT_PULLUP);
  encStateA = (digitalRead(ENC_A_PA) << 1) | digitalRead(ENC_A_PB);
  encStateB = (digitalRead(ENC_B_PA) << 1) | digitalRead(ENC_B_PB);
  encPollA = !(hasInterrupt(ENC_A_PA) && hasInterrupt(ENC_A_PB));
  encPollB = !(hasInterrupt(ENC_B_PA) && hasInterrupt(ENC_B_PB));
  if (!encPollA) {
    attachInterrupt(digitalPinToInterrupt(ENC_A_PA), isrEncA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_A_PB), isrEncA, CHANGE);
  }
  if (!encPollB) {
    attachInterrupt(digitalPinToInterrupt(ENC_B_PA), isrEncB, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_B_PB), isrEncB, CHANGE);
  }
}
Car2::Input readButtons() {
  bool f = digitalRead(BTN_FORWARD) == LOW, b = digitalRead(BTN_BACKWARD) == LOW;
  bool l = digitalRead(BTN_LEFT) == LOW, r = digitalRead(BTN_RIGHT) == LOW;
  Car2::Input in;
  in.neutral = !f && !b && !l && !r; // Both pressed must NOT qualify as neutral.
  in.dir = f == b ? 0 : (f ? 1 : -1);
  in.speed = in.dir ? 255 : 0;
  in.turn = l == r ? 0 : (r ? 127 : -127);
  return in;
}
bool setPCA(uint8_t channel, uint16_t on, uint16_t off) {
  // No lock on failure: the caller keeps its cached value stale and retries next loop.
  return pcaOK && pwm.setPWM(channel, on, off) == 0;
}
bool setDirection(uint8_t in1, uint8_t in2, int dir, bool inverted) {
  if (inverted) dir = -dir;
  // Both low first; enable pins are disabled during every direction change.
  if (!setPCA(in1, 0, 4096) || !setPCA(in2, 0, 4096)) return false;
  if (dir > 0) return setPCA(in2, 4096, 0);
  if (dir < 0) return setPCA(in1, 4096, 0);
  return true;
}
int steeringAngle() {
  int turn = STEER_INVERT ? -control.turn : control.turn;
  int angle = SERVO_CENTER_DEG;
  if (turn >= 0) angle += long(turn) * (SERVO_RIGHT_DEG - SERVO_CENTER_DEG) / 127;
  else angle += long(turn) * (SERVO_CENTER_DEG - SERVO_LEFT_DEG) / 127;
  return Car2::bounded(angle, SERVO_LEFT_DEG, SERVO_RIGHT_DEG);
}
void applyOutputs() {
  if (control.state != Car2::State::Ready || control.speed == 0) cutMotorEnables();
  if (!pcaOK) { cutMotorEnables(); digitalWrite(PIN_WORK_LIGHT, LOW); return; }
  const int angle = steeringAngle();
  if (angle != lastAngle) {
    if (!setPCA(SERVO_CH, 0, map(angle, 0, 180, 150, 600))) return;
    lastAngle = angle;
  }
  if (control.dir != lastDir) {
    cutMotorEnables();
    if (!setDirection(A_IN1, A_IN2, control.dir, MOTOR_A_INVERT) ||
        !setDirection(B_IN1, B_IN2, control.dir, MOTOR_B_INVERT)) return;
    lastDir = control.dir;
  }
  if (control.state != Car2::State::Ready || control.speed == 0) {
    cutMotorEnables();
    lastSpeedA = lastSpeedB = -1;
  } else {
    // Differential: outer wheel +delta, inner wheel -delta (same direction).
    int outer = control.speed, inner = control.speed;
    // Forward only: in reverse (braking while rolling forward) both wheels get the same duty.
    if (control.diff > 0 && control.turn != 0 && control.dir > 0) {
      long delta = long(control.speed) * control.diff * Car2::magnitude(control.turn) / (100L * 127);
      outer = Car2::bounded(control.speed + int(delta), 0, 255);
      inner = Car2::bounded(control.speed - int(delta), 0, 255);
    }
    const bool right = (STEER_INVERT ? -control.turn : control.turn) > 0;
    const int left = right ? outer : inner, rightWheel = right ? inner : outer;
    const int a = MOTOR_A_IS_LEFT ? left : rightWheel, b = MOTOR_A_IS_LEFT ? rightWheel : left;
    if (a != lastSpeedA) {
      int duty = long(a) * PWM_OUT_MAX / 255;
      analogWrite(MOTOR_A_PWM_PIN, PWM_INVERT ? 255 - duty : duty);
      lastSpeedA = a;
    }
    if (b != lastSpeedB) {
      int duty = long(b) * PWM_OUT_MAX / 255;
      analogWrite(MOTOR_B_PWM_PIN, PWM_INVERT ? 255 - duty : duty);
      lastSpeedB = b;
    }
  }
  digitalWrite(PIN_WORK_LIGHT, control.state == Car2::State::Ready ? HIGH : LOW);
}

// No readString, delay, flush, dynamic allocation, or vendor BLE calls in loop.
void pollUART() {
  for (int budget = 0; budget < 64 && Serial.available(); ++budget) {
    const uint8_t c = uint8_t(Serial.read());
    if (c == '!') {
      parser.reset(); control.lock(Car2::Reason::RemoteStop);
      cutMotorEnables(); applyOutputs(); statusRequested = true;
    } else if (c == '?') {
      parser.reset();
      identityRequested = true;
      statusRequested = true;
    } else if (parser.push(c, millis())) {
      if (uartSession.accept(parser.command, control, millis())) {
        if (control.state != Car2::State::Ready) cutMotorEnables();
        statusRequested = true;
      }
    }
  }
}
void sendStatus(uint32_t now) {
  // TX is chunked: even a full/blocked serial ring must not block stop commands/RX.
  static char tx[128];
  static size_t length = 0, offset = 0;
  if (offset == length && identityRequested) {
    const char identity[] = "CAR2-UART,1," FW_VERSION "\n";
    memcpy(tx, identity, sizeof(identity)-1);
    length = sizeof(identity)-1; offset = 0; identityRequested = false;
  }
  if (offset == length && (statusRequested || uint32_t(now - lastStatus) >= 100)) {
    uint32_t a, b;
    noInterrupts(); a = encCountA; b = encCountB; interrupts();
    // Bit 1 is reserved and always zero: there is no physical ESTOP input.
    unsigned flags = (control.source == Car2::Source::UART ? 1 : 0) |
      (pcaOK ? 4 : 0) | (control.source == Car2::Source::BLE ? 8 : 0) |
      (encPollA ? 16 : 0) | (encPollB ? 32 : 0);
    int n = snprintf(tx, sizeof(tx), "@S2,1,%lu,%u,%u,%u,%u,%d,%d,%d,%lu,%lu",
      (unsigned long)uartSession.id, unsigned(uartSession.seq), unsigned(control.state),
      unsigned(control.reason), flags, control.dir, control.speed, lastAngle,
      (unsigned long)a, (unsigned long)b);
    if (n <= 0 || n > int(sizeof(tx))-7) { length = offset = 0; return; }
    uint16_t crc = Car2::crc16(tx+1, size_t(n-1));
    snprintf(tx+n, sizeof(tx)-size_t(n), "*%04X\n", unsigned(crc));
    length = size_t(n)+6; offset = 0;
    lastStatus = now; statusRequested = false;
  }
  for (uint8_t budget = 0; budget < 16 && offset < length && Serial.availableForWrite() > 0; ++budget)
    Serial.write(uint8_t(tx[offset++]));
}
// Vendor API may wait for replies, so use it only during setup with motors off.
bool initPCA() {
  if (!pwm.begin()) return false;
#if PCA_CALIBRATE_OSC
  pwm.setOscillatorFrequency(PCA_OSC_HZ);
#endif
  pwm.setPWMFreq(50);
  lastDir = -99; lastAngle = -1; // Force servo/direction rewrite after (re)init.
  return true;
}
bool initBLE() {
  uint8_t address[6] = {0x11,0x22,0x33,0x44,0x55,0x66};
  uint8_t name[] = {'B','M','C','_','C','A','R'};
  uint8_t adv[] = {0x02,0x01,0x06}, scan[] = {0x03,0x02,0x0f,0x18};
  delay(60);
  ble.begin(BAUD_115200);
  if (!ble.setAddress(address) || !ble.setName(sizeof(name), name)) return false;
  if (!ble.setAdvIntv(160,160,7) || !ble.setAdvData(APPEND_NAME,sizeof(adv),adv)) return false;
  if (!ble.setScanData(sizeof(scan),scan) || !ble.setTXpower(0x0F)) return false;
  if (!ble.setCrystalOffset(0x04) || !ble.setFeature(FEATURE_DIR,AUTO_SEND_SATUS)) return false;
  return ble.setAdvCtrl(ENABLE);
}
void handleBLEFrame(uint32_t now) {
  const uint8_t *b = bleParser.data;
  const uint8_t n = bleParser.length;
  if (n >= 4 && b[0] == 0 && b[1] == 0 && b[2] == 0) {
    const bool connected = (b[3] & 1) != 0;
    if (connected != bleConnected) {
      bleConnected = connected;
      bleHandshakeSeen = false;
      if (!connected) control.release(Car2::Source::BLE);
    }
    bleStatusRequested = statusRequested = true;
  } else if (n == 6 && b[0] == 0 && b[1] == 0xF2 && b[2] == 0xFF && bleConnected) {
    if (b[3] == 'H' && b[4] == 0 && b[5] == 0 && !bleHandshakeSeen) {
      bleHandshakeSeen = true;
      control.claim(Car2::Source::BLE, now);
      bleStatusRequested = true;
    } else if (b[3] == 'M' && control.source == Car2::Source::BLE)
      control.receiveMove(b[4], b[5], now);
    else if (b[3] == 'S' && b[4] == 0 && b[5] == 0)
      control.lock(Car2::Reason::RemoteStop); // Either source may always stop.
    else if (b[3] == 'Q' && b[4] == 0 && b[5] == 0)
      bleStatusRequested = true;
    statusRequested = true;
  }
  if (control.state != Car2::State::Ready) cutMotorEnables();
}
void pollBLE() {
  for (int budget = 0; budget < 64 && Serial3.available(); ++budget)
    if (bleParser.push(uint8_t(Serial3.read()), millis())) handleBLEFrame(millis());
}
void sendBLEStatus(uint32_t now) {
  if (!bleConnected || (!bleStatusRequested && uint32_t(now-lastBLEStatus) < 100)) return;
  uint8_t frame[21] = {0x77,19,0x20,0xF1,0xFF};
  uint8_t *s = frame + 5;
  uint32_t a, b;
  noInterrupts(); a = encCountA; b = encCountB; interrupts();
  s[0] = 'T'; s[1] = 3; // v3: no physical switches, exclusive BLE/UART source.
  s[2] = uint8_t(control.state); s[3] = uint8_t(control.reason);
  s[4] = (bleConnected ? 1 : 0) | (pcaOK ? 4 : 0) |
         (control.source == Car2::Source::BLE ? 8 : 0) |
         (encPollA ? 16 : 0) | (encPollB ? 32 : 0);
  s[5] = uint8_t(control.dir+128); s[6] = control.speed;
  s[7] = lastAngle < 0 ? 255 : lastAngle;
  for (int i=0; i<4; ++i) { s[8+i] = uint8_t(a >> (8*i)); s[12+i] = uint8_t(b >> (8*i)); }
  if (Serial3.availableForWrite() < int(sizeof(frame))) return;
  Serial3.write(frame, sizeof(frame));
  bleStatusRequested = false; lastBLEStatus = now;
}
void setup() {
  cutMotorEnables();
  pinMode(PIN_WORK_LIGHT, OUTPUT); digitalWrite(PIN_WORK_LIGHT, LOW);
  // A1 and D10 are intentionally not configured, read, or attached to interrupts.
  pinMode(BTN_FORWARD, INPUT_PULLUP); pinMode(BTN_BACKWARD, INPUT_PULLUP);
  pinMode(BTN_LEFT, INPUT_PULLUP); pinMode(BTN_RIGHT, INPUT_PULLUP);
  Serial.begin(115200);
  setupEncoders();
  analogWriteResolution(8);
  Wire1.begin();
  Wire1.setWireTimeout(5000, true);
  pcaOK = initPCA(); // Failure only disables outputs until a later re-probe succeeds.
  lastPCAProbe = millis();
  applyOutputs();
  bleOK = initBLE(); // BLE failure leaves wired UART available.
  bleParser.reset();
  parser.reset();
  applyOutputs();
}
void loop() {
  uint32_t now = millis();
  control.checkLoop(now);
  if (control.state != Car2::State::Ready) cutMotorEnables();
  if (encPollA) isrEncA();
  if (encPollB) isrEncB();
  pollUART();
  if (bleOK) pollBLE();
  now = millis();
  // Direction buttons are inactive. A new connection must explicitly claim control.
  control.tick(now);
  if (!pcaOK && uint32_t(now - lastPCAProbe) >= 1000) {
    lastPCAProbe = now;
    pcaOK = initPCA();
  }
  applyOutputs();
  sendStatus(millis());
  if (bleOK) sendBLEStatus(millis());
}
