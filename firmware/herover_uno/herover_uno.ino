// herover_uno: motor controller for a herover built with an Arduino Uno R3
// (or a clone or Nano, ATmega328P) in place of the OpenRB-150. Same job as
// firmware/herover_openrb: reads body-frame velocity commands as text lines
// and drives the four mecanum wheels (4x XL430) in velocity mode:
//
//   CMD <vx> <vy> <wz>\n    m/s, m/s, rad/s (REP-103: x fwd, y left, z CCW)
//   STOP\n                  all wheels to zero
//
// Lines come from the ESP32 on pin 8 (AltSoftSerial at CMD_BAUD) and from the
// USB serial monitor (at DXL_BAUD, 1000000). Every valid line is applied.
//
// Send-only motor bus. The Uno has one hardware UART. Its TX (pin 1) drives
// the motors' DATA line directly at DXL_BAUD, and the Uno never listens to
// the motors. Every motor packet is a broadcast write or a sync write, which
// no motor answers (see dxl_tx.h). So the Uno cannot check that a motor is
// there or that it took a command; a lost packet is replaced by the next
// command, 100 ms later at the bridge's rate.
//
// Pin 1 also feeds the USB chip, so text printed on Serial shows in the
// serial monitor (at 1000000 baud) and goes onto the motor bus as well, where
// the motors ignore it: ASCII text never contains the FF FF FD packet header.
// Motor packets show up in the monitor as stray symbols.
//
// Watchdog: as on the OpenRB, when no valid line has arrived for
// CMD_TIMEOUT_MS the wheels are stopped. The stop cannot be acknowledged, so
// it is sent STOP_REPEATS times.

#if !defined(__AVR_ATmega328P__)
  #error "herover_uno is for an Arduino Uno R3 (or clone / Nano, ATmega328P): select board Arduino Uno and its port. For an OpenRB-150 use firmware/herover_openrb."
#endif

#include <AltSoftSerial.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "dxl_tx.h"
#include "mecanum.h"

// Receives on pin 8 (fixed on the Uno). It also claims pin 9 (its TX, left
// unconnected) and stops PWM on pin 10.
AltSoftSerial cmdSerial;

// Order matches WheelRpm: FL, FR, RL, RR.
const uint8_t MOTOR_ID[4] = {DXL_ID_FL, DXL_ID_FR, DXL_ID_RL, DXL_ID_RR};
const bool MOTOR_INVERT[4] = {INVERT_FL, INVERT_FR, INVERT_RL, INVERT_RR};

uint8_t packet[DXL_MAX_PACKET];

// Line input. Defined up here, ahead of every function, because the Arduino
// builder inserts its generated prototypes before the first function.
#define LINE_LEN 64

struct LineReader {
  Stream* in;
  char buf[LINE_LEN];
  uint8_t len;
  bool overflow;  // current line is too long: drop it up to the newline
  uint16_t ok;    // valid lines since the last stats print
  uint16_t bad;   // malformed or too long
};

LineReader cmdLink = {&cmdSerial, {0}, 0, false, 0, 0};
LineReader usbLink = {&Serial, {0}, 0, false, 0, 0};

// Watchdog: armed by every valid command, disarmed once the timeout stop has
// been sent STOP_REPEATS times. Off at boot, where the motors are at zero.
bool watchdogArmed = false;
unsigned long lastCmdMs = 0;
uint8_t stopsSent = 0;
unsigned long lastStopMs = 0;

bool ledLit = false;
unsigned long ledOnMs = 0;
unsigned long lastStatsMs = 0;

// ---------------- motors ----------------

void sendPacket(size_t len) {
  if (len > 0) Serial.write(packet, len);
}

// One byte to every motor, then a pause so a motor can store an EEPROM value
// before the next packet arrives.
void broadcastByte(uint16_t addr, uint8_t value) {
  sendPacket(dxlBuildBroadcastWrite(packet, addr, &value, 1));
  Serial.flush();
  delay(SETUP_GAP_MS);
}

// One sync write of all four wheel speeds, so the wheels change together.
void applyTwist(float vx, float vy, float wz) {
  const WheelRpm w = mecanumIK(vx, vy, wz, WHEEL_RADIUS_M, HALF_WHEELBASE_M,
                               HALF_TRACK_M, MAX_WHEEL_RPM);
  const float rpm[4] = {w.fl, w.fr, w.rl, w.rr};

  int32_t raw[4];
  for (int i = 0; i < 4; i++) {
    const float v = MOTOR_INVERT[i] ? -rpm[i] : rpm[i];
    raw[i] = lroundf(v / DXL_VELOCITY_UNIT_RPM);
  }
  sendPacket(dxlBuildSyncWrite32(packet, DXL_ADDR_GOAL_VELOCITY, MOTOR_ID,
                                 raw, 4));

#if DEBUG_PRINT
  Serial.print("applied ");
  Serial.print(vx, 3); Serial.print(' ');
  Serial.print(vy, 3); Serial.print(' ');
  Serial.print(wz, 3); Serial.print(" -> rpm ");
  Serial.print(w.fl, 1); Serial.print(' ');
  Serial.print(w.fr, 1); Serial.print(' ');
  Serial.print(w.rl, 1); Serial.print(' ');
  Serial.println(w.rr, 1);
#endif
}

// Velocity mode, torque on, stopped: the same writes the OpenRB makes, sent
// to every motor at once. Repeated because the Uno cannot tell when the
// motors have finished booting.
void setupMotors() {
  // Stop at once: after a reset of the Uno alone (serial monitor opened,
  // reset button) the motors are still up and may still be turning.
  applyTwist(0.0f, 0.0f, 0.0f);
  delay(MOTOR_BOOT_MS);
  for (int n = 0; n < SETUP_ROUNDS; n++) {
    if (n > 0) delay(SETUP_ROUND_MS);
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 0);
    broadcastByte(DXL_ADDR_OPERATING_MODE, DXL_OP_VELOCITY);
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 1);
    applyTwist(0.0f, 0.0f, 0.0f);
  }
}

// ---------------- watchdog ----------------

void commandReceived() {
  lastCmdMs = millis();
  watchdogArmed = true;
  stopsSent = 0;
  digitalWrite(LED_BUILTIN, HIGH);
  ledLit = true;
  ledOnMs = millis();
}

// Stop the wheels once the commands have stopped: STOP_REPEATS stops,
// STOP_REPEAT_MS apart, as none of them can be acknowledged.
void checkWatchdog() {
  if (!watchdogArmed || millis() - lastCmdMs < CMD_TIMEOUT_MS) return;
  if (stopsSent > 0 && millis() - lastStopMs < STOP_REPEAT_MS) return;
  applyTwist(0.0f, 0.0f, 0.0f);
  lastStopMs = millis();
  if (++stopsSent < STOP_REPEATS) return;
  watchdogArmed = false;
  Serial.print("no command for ");
  Serial.print(CMD_TIMEOUT_MS);
  Serial.println(" ms: stopped");
}

// ---------------- diagnostics ----------------

void serviceLed() {
  if (ledLit && millis() - ledOnMs >= LED_PULSE_MS) {
    digitalWrite(LED_BUILTIN, LOW);
    ledLit = false;
  }
}

// Link quality of the ESP32 line, printed only while it carries traffic.
void printStats() {
#if STATS_MS > 0
  if (millis() - lastStatsMs < STATS_MS) return;
  lastStatsMs = millis();
  if (cmdLink.ok == 0 && cmdLink.bad == 0) return;
  Serial.print("link ok ");
  Serial.print(cmdLink.ok);
  Serial.print(" bad ");
  Serial.println(cmdLink.bad);
  cmdLink.ok = 0;
  cmdLink.bad = 0;
#endif
}

// ---------------- parsing ----------------

// One whole token -> finite float. Rejects trailing junk, NaN, inf and
// absurd magnitudes (no herover command is anywhere near 1000 m/s). strtod,
// as avr-libc has no strtof; double is 32-bit on AVR anyway.
bool parseFloatToken(const char* tok, float& out) {
  if (!tok) return false;
  char* end;
  out = (float)strtod(tok, &end);
  if (end == tok || *end != '\0') return false;
  return fabsf(out) < 1.0e3f;  // false for NaN too
}

// True if the line was a valid command (and was applied).
bool processLine(char* line) {
  const char* SEP = " \t";
  char* cmd = strtok(line, SEP);
  if (!cmd) return false;

  if (strcmp(cmd, "CMD") == 0) {
    float vx, vy, wz;
    if (!parseFloatToken(strtok(NULL, SEP), vx)) return false;
    if (!parseFloatToken(strtok(NULL, SEP), vy)) return false;
    if (!parseFloatToken(strtok(NULL, SEP), wz)) return false;
    // Exactly three numbers. This also rejects the WiFi-side
    // "CMD <id> vx vy wz" form, which would otherwise read the id as vx.
    if (strtok(NULL, SEP) != NULL) return false;
    commandReceived();
    applyTwist(vx, vy, wz);
    return true;
  }
  if (strcmp(cmd, "STOP") == 0) {
    commandReceived();
    applyTwist(0.0f, 0.0f, 0.0f);
    return true;
  }
  return false;
}

// ---------------- line input ----------------

void poll(LineReader& r) {
  while (r.in->available()) {
    const char c = (char)r.in->read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (r.overflow) {
        r.bad++;
      } else if (r.len > 0) {
        r.buf[r.len] = '\0';
        if (processLine(r.buf)) {
          r.ok++;
        } else {
          r.bad++;
        }
      }
      r.len = 0;
      r.overflow = false;
      continue;
    }
    if (r.overflow) continue;
    if (r.len < LINE_LEN - 1) {
      r.buf[r.len++] = c;
    } else {
      r.overflow = true;
    }
  }
}

// ---------------- setup / loop ----------------

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(DXL_BAUD);  // TX: motors + USB monitor. RX: USB monitor.
  Serial.println();
  Serial.println("herover_uno: setting up motors");
  setupMotors();
  // Drop anything typed during setup instead of applying it seconds late;
  // the ESP32 link is opened only now for the same reason.
  while (Serial.available()) Serial.read();
  cmdSerial.begin(CMD_BAUD);
  Serial.print("herover_uno ready: ESP32 on pin 8 at ");
  Serial.print(CMD_BAUD);
  Serial.println(" baud; motors are send-only and not checked");
}

void loop() {
  poll(cmdLink);
  poll(usbLink);
  checkWatchdog();
  serviceLed();
  printStats();
}
