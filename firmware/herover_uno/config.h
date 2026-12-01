// herover_uno configuration. Identical on every Uno herover: the Uno has no
// robot id, addressing is done upstream (ESP32 / RPi), so one build fits all.
#pragma once

// ======================================================================
// Shared with firmware/herover_openrb/config.h: same values on both kinds
// of robot. An Arduino sketch cannot include files from another sketch
// folder, so they are copied; test/test_firmware_sync.py fails if the two
// files differ. Change them in both. Comments are in herover_openrb.
// ======================================================================

// ---------------- geometry (SI) ----------------
#define WHEEL_RADIUS_M    0.0395f  // wheel diameter 79 mm / 2
#define HALF_WHEELBASE_M  0.061f   // lx, centre -> front/rear axle: 122 mm / 2
#define HALF_TRACK_M      0.100f   // ly, centre -> left/right wheel: 200 mm / 2

// Wheel speed ceiling (rpm). Must stay below the motors' Velocity Limit
// (factory 265 x 0.229 = 60.7 rpm): an X-series motor rejects a Goal Velocity
// above it, and the Uno would not even notice (it never hears the motors).
#define MAX_WHEEL_RPM     45.0f

// ---------------- motors ----------------
#define DXL_ID_FL 3
#define DXL_ID_FR 4
#define DXL_ID_RL 1
#define DXL_ID_RR 2
#define INVERT_FL false
#define INVERT_FR true
#define INVERT_RL false
#define INVERT_RR true

// Must match the motors' Baud Rate. 1 Mbps also suits the Uno: it divides
// exactly from the 16 MHz clock. The USB serial monitor runs at this rate too.
#define DXL_BAUD     1000000

// ---------------- watchdog ----------------
#define CMD_TIMEOUT_MS 2000

// 1 = print every applied command on Serial (USB monitor at DXL_BAUD).
#define DEBUG_PRINT  0

// ======================================================================
// Uno only.
// ======================================================================

// ---------------- command link (ESP32 -> Uno pin 8) ----------------
// AltSoftSerial, whose receive pin is fixed to 8 on the Uno. It is reliable
// only up to about 31250 baud on a 16 MHz AVR, hence 19200 rather than the
// OpenRB's 115200. Set OPENRB_BAUD in this robot's
// firmware/herover_esp32/config.h to the same value.
#define CMD_BAUD     19200

// ---------------- motor setup at boot ----------------
// The Uno cannot ask whether the motors are up, so after MOTOR_BOOT_MS it
// sends the setup (torque off, velocity mode, torque on, speed 0)
// SETUP_ROUNDS times, SETUP_ROUND_MS apart, to catch a motor that boots late.
// SETUP_GAP_MS between packets gives a motor time to store the Operating Mode
// (EEPROM) before the next write arrives.
#define MOTOR_BOOT_MS   500
#define SETUP_ROUNDS    3
#define SETUP_ROUND_MS  500
#define SETUP_GAP_MS    20

// ---------------- watchdog stop ----------------
// The stop cannot be acknowledged, so it is sent STOP_REPEATS times,
// STOP_REPEAT_MS apart.
#define STOP_REPEATS    3
#define STOP_REPEAT_MS  100

// ---------------- diagnostics ----------------
// Onboard LED (pin 13) lights for LED_PULSE_MS on every valid command.
#define LED_PULSE_MS    50
// While commands arrive from the ESP32, print "link ok N bad M" every
// STATS_MS. 0 = off.
#define STATS_MS        5000
