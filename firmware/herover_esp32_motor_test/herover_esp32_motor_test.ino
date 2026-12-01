// SHELVED (2026-11-26): no wheel turned in the first test, but the ESP32 used
// was later found with a dead GPIO17, so the test proved nothing. Retry with
// an ESP32 whose GPIO17 reads 3.3 V idle; if the motors still ignore it, fit
// a 74AHCT125. Not maintained or sync-checked; see README "Which board".
//
// herover_esp32_motor_test: bench test for an ESP32-only herover, whose
// ESP32 drives the four XL430s itself (firmware/herover_esp32_direct). No
// WiFi needed.
//
// Once after boot:
//   1. Wheels: each wheel in turn (FL, FR, RL, RR) runs forward, stops, runs
//      backward, stops. "Forward" applies the same INVERT_* as the main
//      firmware, so every wheel should roll the robot forward in its forward
//      phase. That checks the IDs and the INVERT_* flags.
//   2. LED blink test, LED_TEST_MS long: all four motor LEDs flash together,
//      twice a second, each flash one packet to switch on and one to switch
//      off. A motor that misses a flash, or stays lit, missed a packet. This
//      is the check for a marginal DATA signal (no level shifter): every LED
//      must keep in step for the whole test.
// Then everything stops and the sketch idles. Press reset (EN) to run it
// again. Put the robot on blocks first.
//
// The motor bus is send-only, as in herover_esp32_direct (see dxl_tx.h): the test cannot check that a motor is there or measure its
// speed, so watch the wheels and LEDs. Progress goes to the USB serial
// monitor at 115200. The onboard LED blinks fast while the test runs and
// slowly once it is done.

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

// Motor DATA wire: the same pin as DXL_TX_PIN in herover_esp32_direct/config.h.
// RX is opened but never wired or read.
#if defined(CONFIG_IDF_TARGET_ESP32)        // NodeMCU-32S, DevKitC (WROOM)
  #define DXL_RX_PIN 16
  #define DXL_TX_PIN 17
#elif defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3)
  #define DXL_RX_PIN 18
  #define DXL_TX_PIN 17
#elif defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C6)
  #define DXL_RX_PIN 4
  #define DXL_TX_PIN 5
#else
  #error "Unknown ESP32 variant: set DXL_RX_PIN / DXL_TX_PIN"
#endif

// Onboard LED: the board's LED_BUILTIN, else GPIO2 (as in herover_esp32_direct).
#ifdef LED_BUILTIN
  #define STATUS_LED_PIN LED_BUILTIN
#else
  #define STATUS_LED_PIN 2
#endif

// ---------------- test settings ----------------
#define TEST_RPM       40.0f   // below the 45 rpm limit of the main
#define RUN_MS         2000    // each direction
#define PAUSE_MS       1000    // stopped between phases
#define START_DELAY_MS 3000    // time to step back after reset
#define MOTOR_BOOT_MS  500     // motors' own start-up after power-on
#define SETUP_GAP_MS   20      // between setup packets (EEPROM write time)
#define LED_TEST_MS    120000  // LED blink test length
#define LED_PERIOD_MS  500     // one flash every ...
#define LED_ON_MS      100     // ... lasting this long
#define BLINK_TEST_MS  100     // onboard LED toggle period while running
#define BLINK_DONE_MS  1000    // onboard LED toggle period once done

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

HardwareSerial Motors(1);
uint8_t packet[DXL_MAX_PACKET];

unsigned long blinkMs = BLINK_TEST_MS;
unsigned long lastToggleMs = 0;
bool ledOn = false;

// Toggles the onboard LED every blinkMs; call it often.
void updateLed() {
  if (millis() - lastToggleMs < blinkMs) return;
  lastToggleMs = millis();
  ledOn = !ledOn;
  digitalWrite(STATUS_LED_PIN, ledOn ? HIGH : LOW);
}

// delay() that keeps the onboard LED blinking.
void waitBlinking(unsigned long ms) {
  const unsigned long start = millis();
  while (millis() - start < ms) {
    updateLed();
    delay(1);
  }
}

void sendPacket(size_t len) {
  if (len > 0) Motors.write(packet, len);
}

// One byte to every motor at once.
void broadcastByte(uint16_t addr, uint8_t value) {
  sendPacket(dxlBuildBroadcastWrite(packet, addr, &value, 1));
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
  sendPacket(dxlBuildSyncWrite32(packet, DXL_ADDR_GOAL_VELOCITY, ids, raw, 4));
}

void stopAll() {
  setWheel(-1, 0.0f);
}

// Runs one motor at rpm (wheel-forward positive) for RUN_MS, then stops it
// and pauses.
void runPhase(int i, float rpm, const char* label) {
  Serial.printf("  %s at %.1f rpm\n", label, rpm);
  setWheel(i, rpm);
  waitBlinking(RUN_MS);
  stopAll();
  waitBlinking(PAUSE_MS);
}

void ledTest() {
  Serial.printf("LED test, %d s: all four motor LEDs flash together twice a "
                "second.\n", LED_TEST_MS / 1000);
  Serial.println("  A motor that misses a flash, or stays lit, missed a packet.");
  const unsigned long start = millis();
  unsigned long flashes = 0;
  while (millis() - start < LED_TEST_MS) {
    const unsigned long t0 = millis();
    broadcastByte(DXL_ADDR_LED, 1);
    waitBlinking(LED_ON_MS);
    broadcastByte(DXL_ADDR_LED, 0);
    flashes++;
    const unsigned long elapsed = millis() - t0;
    if (elapsed < LED_PERIOD_MS) waitBlinking(LED_PERIOD_MS - elapsed);
  }
  Serial.printf("  done: %lu flashes, %lu packets per motor\n", flashes,
                flashes * 2);
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  Serial.begin(115200);
  Motors.begin(DXL_BAUD, SERIAL_8N1, DXL_RX_PIN, DXL_TX_PIN);
  waitBlinking(1000);  // let a serial monitor catch the first lines
  Serial.println();
  Serial.println("herover_esp32_motor_test");

  stopAll();
  waitBlinking(MOTOR_BOOT_MS);
  // Velocity mode, torque on, stopped, for every motor at once. Twice, in
  // case a motor was still booting the first time.
  for (int n = 0; n < 2; n++) {
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 0);
    Motors.flush();
    delay(SETUP_GAP_MS);
    broadcastByte(DXL_ADDR_OPERATING_MODE, DXL_OP_VELOCITY);
    Motors.flush();
    delay(SETUP_GAP_MS);
    broadcastByte(DXL_ADDR_TORQUE_ENABLE, 1);
    stopAll();
    waitBlinking(500);
  }

  Serial.printf("starting in %d s\n", START_DELAY_MS / 1000);
  waitBlinking(START_DELAY_MS);

  for (int i = 0; i < 4; i++) {
    Serial.printf("%s (id %d)\n", MOTORS[i].name, MOTORS[i].id);
    runPhase(i, TEST_RPM, "forward");
    runPhase(i, -TEST_RPM, "backward");
  }

  ledTest();

  stopAll();
  broadcastByte(DXL_ADDR_LED, 0);
  Serial.println("done, all stopped. Reset (EN) to run again.");
  blinkMs = BLINK_DONE_MS;
}

void loop() {
  updateLed();
  delay(1);
}
