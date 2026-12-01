// herover_esp32_direct configuration: the per-board settings (id, pins, LED,
// network). ROBOT_ID (and the static IP, if used) is the only thing that
// differs between robots. The robot's geometry, motor ids and drive settings
// are in drive_config.h.
#pragma once

#include <Arduino.h>

// Unique per robot; must match `id` for this robot in config/robots.yaml.
// Datagrams carrying another id are dropped (catches swapped IPs).
#define ROBOT_ID 1

#define UDP_PORT 5005  // must match udp_port in config/robots.yaml

// ---------------- motor DATA wire ----------------
// UART1 TX drives the XL430s' DATA line at DXL_BAUD, send-only. RX is opened
// but never wired or read. Both pins are always set explicitly (on core 2.x,
// -1 falls back to UART1's default pins, which are the flash pins on a classic
// ESP32). Same pins as herover_esp32 uses for its link to a controller, so
// the wire to GPIO17 stays in the same place.

// Uncomment to override the per-chip defaults below.
// #define DXL_RX_PIN 16
// #define DXL_TX_PIN 17

#ifndef DXL_TX_PIN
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
    #error "Unknown ESP32 variant: set DXL_RX_PIN / DXL_TX_PIN in config.h"
  #endif
#endif

// ---------------- status LED ----------------
// 1 = light the onboard LED for LED_PULSE_MS after each command applied from
// WiFi: one flash per command, steady while commands stream faster.
#define USE_STATUS_LED 1
#define LED_PULSE_MS   50

// Uncomment to override: the board's LED_BUILTIN, else GPIO2. "ESP32 Dev
// Module" defines no LED_BUILTIN, but most such boards have the LED on GPIO2.
// #define STATUS_LED_PIN 2

#ifndef STATUS_LED_PIN
  #ifdef LED_BUILTIN
    #define STATUS_LED_PIN LED_BUILTIN
  #else
    #define STATUS_LED_PIN 2
  #endif
#endif

// ---------------- network ----------------
// 0 = DHCP (reserve the address on the router so robots.yaml stays valid).
// 1 = fixed address below. Either way the IP is printed on USB at connect.
#define USE_STATIC_IP 0
#define STATIC_IP      192, 168, 1, 101
#define STATIC_GATEWAY 192, 168, 1, 1
#define STATIC_SUBNET  255, 255, 255, 0
