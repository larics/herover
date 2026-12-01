// herover_uno_motor_test: bench test for the four XL430 wheels of an Uno
// herover, no ESP32 or serial commands needed.
//
// Once after boot, each wheel in turn (FL, FR, RL, RR) runs forward, stops,
// runs backward, stops; then everything stops and the sketch idles. Press
// reset to run it again. Put the robot on blocks first.
//
// "Forward" applies the same INVERT_* as the main firmware, so every wheel
// should roll the robot forward in its forward phase. That checks the IDs
// (the right wheel moves) and the INVERT_* flags (it moves the right way).
//
// The motor bus is send-only, as in herover_uno (see dxl_tx.h), so unlike the
// OpenRB test this one cannot check that a motor is there or measure its
// speed: watch the wheels. Progress goes to the USB serial monitor at
// 1000000 baud (motor packets show up there as stray symbols). The onboard LED
// blinks fast while the test runs (wheels may move) and slowly once it is
// done.

#if !defined(__AVR_ATmega328P__)
  #error "herover_uno_motor_test is for an Arduino Uno R3 (or clone / Nano, ATmega328P): select board Arduino Uno and its port. For an OpenRB-150 use firmware/herover_openrb_motor_test."
#endif

#include <math.h>

#include "dxl_tx.h"

// Copied from firmware/herover_openrb/config.h; keep in sync (checked by
// test/test_firmware_sync.py). An Arduino sketch cannot include files from
// another sketch folder.
#define DXL_ID_FL 3
#define DXL_ID_FR 4
#define DXL_ID_RL 1
#define DXL_ID_RR 2
#define INVERT_FL false
#define INVERT_FR true
#define INVERT_RL false
#define INVERT_RR true
#define DXL_BAUD     1000000

// ---------------- test settings ----------------
#define TEST_RPM       40.0f  // below the 45 rpm limit of the main
#define RUN_MS         2000   // each direction
#define PAUSE_MS       1000   // stopped between phases
#define START_DELAY_MS 3000   // time to step back after reset
#define MOTOR_BOOT_MS  500    // motors' own start-up after power-on
#define SETUP_GAP_MS   20     // between setup packets (EEPROM write time)
#define BLINK_TEST_MS  100    // LED toggle period while the test runs
#define BLINK_DONE_MS  1000   // LED toggle period once it is done

struct Motor {
  const char* name;
  uint8_t id;
  bool invert;
};

// Order matches the sync write below: FL, FR, RL, RR.
const Motor MOTORS[4] = {
  {"FL", DXL_ID_FL, INVERT_FL},
  {"FR", DXL_ID_FR, INVERT_FR},
  {"RL", DXL_ID_RL, INVERT_RL},
  {"RR", DXL_ID_RR, INVERT_RR},
};

uint8_t packet[DXL_MAX_PACKET];

unsigned long blinkMs = BLINK_TEST_MS;
unsigned long lastToggleMs = 0;
bool ledOn = false;

// Toggles the LED every blinkMs; call it often.
void updateLed() {
  if (millis() - lastToggleMs < blinkMs) return;
  lastToggleMs = millis();
  ledOn = !ledOn;
  digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
}

// delay() that keeps the LED blinking.
void waitBlinking(unsigned long ms) {
  const unsigned long start = millis();
  while (millis() - start < ms) updateLed();
}

void broadcastByte(uint16_t addr, uint8_t value) {
  const size_t len = dxlBuildBroadcastWrite(packet, addr, &value, 1);
  if (len > 0) Serial.write(packet, len);
  Serial.flush();
  delay(SETUP_GAP_MS);
}

// Wheel-forward rpm for motor `active`, zero for the others, in one sync
// write. active < 0 stops all four.
void setWheel(int active, float rpm) {
  uint8_t ids[4];
  int32_t raw[4];
  for (int i = 0; i < 4; i++) {
    ids[i] = MOTORS[i].id;
    float v = (i == active) ? rpm : 0.0f;
    if (MOTORS[i].invert) v = -v;
    raw[i] = lroundf(v / DXL_VELOCITY_UNIT_RPM);
  }
  const size_t len = dxlBuildSyncWrite32(packet, DXL_ADDR_GOAL_VELOCITY, ids,
                                         raw, 4);
  if (len > 0) Serial.write(packet, len);
}

void stopAll() {
  setWheel(-1, 0.0f);
}

// Runs one motor at rpm (wheel-forward positive) for RUN_MS, then stops it
// and pauses.
void runPhase(int i, float rpm, const char* label) {
  Serial.print("  ");
  Serial.print(label);
  Serial.print(" at ");
  Serial.print(rpm, 1);
  Serial.println(" rpm");
  setWheel(i, rpm);
  waitBlinking(RUN_MS);
  stopAll();
  waitBlinking(PAUSE_MS);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(DXL_BAUD);  // motors + USB monitor share this TX pin
  Serial.println();
  Serial.println("herover_uno_motor_test");

  waitBlinking(MOTOR_BOOT_MS);
  // Velocity mode, torque on, stopped, for every motor at once. Twice, in
  // case a motor was still booting the first time.
  for (int n = 0; n < 2; n++) {
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 0);
    broadcastByte(DXL_ADDR_OPERATING_MODE, DXL_OP_VELOCITY);
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 1);
    stopAll();
    waitBlinking(500);
  }

  Serial.print("starting in ");
  Serial.print(START_DELAY_MS / 1000);
  Serial.println(" s");
  waitBlinking(START_DELAY_MS);

  for (int i = 0; i < 4; i++) {
    Serial.print(MOTORS[i].name);
    Serial.print(" (id ");
    Serial.print(MOTORS[i].id);
    Serial.println(")");
    runPhase(i, TEST_RPM, "forward");
    runPhase(i, -TEST_RPM, "backward");
  }

  stopAll();
  Serial.println("done, all stopped. Reset to run again.");
  blinkMs = BLINK_DONE_MS;
}

void loop() {
  updateLed();
}
