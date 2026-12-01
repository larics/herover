// The ESP32 drives the four XL430s itself and does the motor controller's
// job: mecanum IK, one sync write per command, the command watchdog, and
// bench commands typed into the USB serial monitor.
//
// Send-only, as on the Uno: DXL_TX_PIN drives the motors' DATA line and the
// ESP32 never listens, so only broadcast and sync writes go out (see
// dxl_tx.h). So nothing here can check that a motor is there or that it took a
// command; a lost packet is replaced by the next command.
//
// Included only by herover_esp32_direct.ino.
#pragma once

#include <Arduino.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "drive_config.h"
#include "dxl_tx.h"
#include "mecanum.h"

namespace drive {

// Order matches WheelRpm: FL, FR, RL, RR.
static const uint8_t MOTOR_ID[4] = {DXL_ID_FL, DXL_ID_FR, DXL_ID_RL, DXL_ID_RR};
static const bool MOTOR_INVERT[4] = {INVERT_FL, INVERT_FR, INVERT_RL, INVERT_RR};

static HardwareSerial* bus = nullptr;
static uint8_t packet[DXL_MAX_PACKET];

// Watchdog: armed by every valid command, disarmed once the timeout stop has
// been sent STOP_REPEATS times. Off at boot, where the motors are at zero.
static bool watchdogArmed = false;
static uint32_t lastCmdMs = 0;
static uint8_t stopsSent = 0;
static uint32_t lastStopMs = 0;

// USB bench input.
static const size_t LINE_LEN = 64;
static char usbBuf[LINE_LEN];
static size_t usbLen = 0;
static bool usbOverflow = false;

static void send(size_t len) {
  if (len > 0) bus->write(packet, len);
}

// One byte to every motor, then a pause so a motor can store an EEPROM value
// before the next packet arrives.
static void broadcastByte(uint16_t addr, uint8_t value) {
  send(dxlBuildBroadcastWrite(packet, addr, &value, 1));
  bus->flush();
  delay(SETUP_GAP_MS);
}

// One sync write of all four wheel speeds, so the wheels change together.
static void applyTwist(float vx, float vy, float wz) {
  const WheelRpm w = mecanumIK(vx, vy, wz, WHEEL_RADIUS_M, HALF_WHEELBASE_M,
                               HALF_TRACK_M, MAX_WHEEL_RPM);
  const float rpm[4] = {w.fl, w.fr, w.rl, w.rr};

  int32_t raw[4];
  for (int i = 0; i < 4; i++) {
    const float v = MOTOR_INVERT[i] ? -rpm[i] : rpm[i];
    raw[i] = lroundf(v / DXL_VELOCITY_UNIT_RPM);
  }
  send(dxlBuildSyncWrite32(packet, DXL_ADDR_GOAL_VELOCITY, MOTOR_ID, raw, 4));

#if DEBUG_PRINT
  Serial.printf("applied %.3f %.3f %.3f -> rpm %.1f %.1f %.1f %.1f\n",
                vx, vy, wz, w.fl, w.fr, w.rl, w.rr);
#endif
}

// Opens the motor bus, stops the wheels, sets the motors up and arms the hang
// protection. Blocks for about 2 s.
static void begin(HardwareSerial& port) {
  bus = &port;

  // Stop at once: after a reboot of the ESP32 alone (hang, brownout) the
  // motors are still up and may still be turning.
  applyTwist(0.0f, 0.0f, 0.0f);

  // Velocity mode, torque on, stopped: the same writes the OpenRB makes, sent
  // to every motor at once. Repeated because the ESP32 cannot tell when the
  // motors have finished booting.
  delay(MOTOR_BOOT_MS);
  for (int n = 0; n < SETUP_ROUNDS; n++) {
    if (n > 0) delay(SETUP_ROUND_MS);
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 0);
    broadcastByte(DXL_ADDR_OPERATING_MODE, DXL_OP_VELOCITY);
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 1);
    applyTwist(0.0f, 0.0f, 0.0f);
  }

  // Hang protection: reboot when loop() stops coming round. The core feeds
  // this watchdog at the start of every loop().
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = HANG_TIMEOUT_MS;
  cfg.idle_core_mask = 0;  // watch only the loop task
  cfg.trigger_panic = true;
  esp_task_wdt_reconfigure(&cfg);
  enableLoopWDT();

  // Drop anything typed during setup instead of applying it seconds late.
  while (Serial.available()) Serial.read();
  Serial.println("motors set up (send-only, not checked)");
}

// A valid command, from WiFi or USB.
static void command(float vx, float vy, float wz) {
  lastCmdMs = millis();
  watchdogArmed = true;
  stopsSent = 0;
  applyTwist(vx, vy, wz);
}

// One whole token -> finite float. Rejects trailing junk, NaN, inf and
// absurd magnitudes, like the controllers' parsers.
static bool parseFloatToken(const char* tok, float& out) {
  if (!tok) return false;
  char* end;
  out = strtof(tok, &end);
  if (end == tok || *end != '\0') return false;
  return fabsf(out) < 1.0e3f;  // false for NaN too
}

// A USB bench line: "CMD <vx> <vy> <wz>" or "STOP", as on the controllers.
static void processUsbLine(char* line) {
  const char* SEP = " \t";
  char* cmd = strtok(line, SEP);
  if (!cmd) return;
  if (strcmp(cmd, "CMD") == 0) {
    float vx, vy, wz;
    if (!parseFloatToken(strtok(NULL, SEP), vx)) return;
    if (!parseFloatToken(strtok(NULL, SEP), vy)) return;
    if (!parseFloatToken(strtok(NULL, SEP), wz)) return;
    if (strtok(NULL, SEP) != NULL) return;
    command(vx, vy, wz);
  } else if (strcmp(cmd, "STOP") == 0) {
    command(0.0f, 0.0f, 0.0f);
  }
}

static void pollUsb() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!usbOverflow && usbLen > 0) {
        usbBuf[usbLen] = '\0';
        processUsbLine(usbBuf);
      }
      usbLen = 0;
      usbOverflow = false;
      continue;
    }
    if (usbOverflow) continue;
    if (usbLen < LINE_LEN - 1) {
      usbBuf[usbLen++] = c;
    } else {
      usbOverflow = true;
    }
  }
}

// Stop the wheels once the commands have stopped: STOP_REPEATS stops,
// STOP_REPEAT_MS apart, as none of them can be acknowledged.
static void checkWatchdog() {
  if (!watchdogArmed || millis() - lastCmdMs < CMD_TIMEOUT_MS) return;
  if (stopsSent > 0 && millis() - lastStopMs < STOP_REPEAT_MS) return;
  applyTwist(0.0f, 0.0f, 0.0f);
  lastStopMs = millis();
  if (++stopsSent < STOP_REPEATS) return;
  watchdogArmed = false;
  Serial.printf("no command for %d ms: stopped\n", CMD_TIMEOUT_MS);
}

// Call from every loop().
static void service() {
  pollUsb();
  checkWatchdog();
}

}  // namespace drive
