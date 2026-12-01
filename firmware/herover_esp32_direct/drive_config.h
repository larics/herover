// herover_esp32_direct robot settings: the ESP32 drives the four XL430s
// itself, with no OpenRB or Uno (README: "Wiring: ESP32 only"). The board's
// own settings (id, pins, network) are in config.h.
#pragma once

// ======================================================================
// Shared with firmware/herover_openrb/config.h: same values on every kind
// of robot. An Arduino sketch cannot include files from another sketch
// folder, so they are copied; test/test_firmware_sync.py fails if they
// differ. Change them in all copies. Comments are in herover_openrb.
// ======================================================================

// ---------------- geometry (SI) ----------------
#define WHEEL_RADIUS_M    0.0395f  // wheel diameter 79 mm / 2
#define HALF_WHEELBASE_M  0.061f   // lx, centre -> front/rear axle: 122 mm / 2
#define HALF_TRACK_M      0.100f   // ly, centre -> left/right wheel: 200 mm / 2

// Wheel speed ceiling (rpm). Must stay below the motors' Velocity Limit
// (factory 265 x 0.229 = 60.7 rpm): an X-series motor rejects a Goal Velocity
// above it, and the ESP32 would not notice (it never hears the motors).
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

#define DXL_BAUD     1000000  // must match the motors' Baud Rate

// ---------------- watchdog ----------------
#define CMD_TIMEOUT_MS 2000

// 1 = print every applied command on USB Serial.
#define DEBUG_PRINT  0

// ======================================================================
// ESP32-only robots.
// ======================================================================

// The motors' DATA wire is on DXL_TX_PIN (config.h; GPIO17 on a classic
// ESP32), send-only: nothing is ever read from the motors.

// ---------------- motor setup at boot ----------------
// The ESP32 cannot ask whether the motors are up, so after MOTOR_BOOT_MS it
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

// ---------------- hang protection ----------------
// With no separate controller left to stop the wheels, a hung ESP32 is
// rebooted by the task watchdog when loop() has not come round for this
// long; the first thing it does after the reboot is stop the wheels.
#define HANG_TIMEOUT_MS 3000
