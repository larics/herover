// SHELVED (2026-11-26): no wheel turned in the first test, but the ESP32 used
// was later found with a dead GPIO17, so the test proved nothing. Retry with
// an ESP32 whose GPIO17 reads 3.3 V idle; if the motors still ignore it, fit
// a 74AHCT125. Not maintained or sync-checked; see README "Which board".
//
// herover_esp32_direct: WiFi link and motor driver for an ESP32-only herover,
// which has no OpenRB or Uno. Robots with a motor controller use
// firmware/herover_esp32 instead.
//
// Receives one UDP datagram per velocity command from the ROS 2
// cmd_vel_bridge, exactly as herover_esp32 does, and applies it itself:
//
//   UDP in   : CMD <id> <vx> <vy> <wz>\n   (m/s, m/s, rad/s)
//   motors   : mecanum IK -> one sync write of the four wheel speeds,
//              GPIO17 -> XL430 DATA at 1 Mbps, send-only (drive.h)
//   USB bench: CMD <vx> <vy> <wz>\n or STOP\n from the serial monitor
//
// Every valid datagram addressed to ROBOT_ID is applied, including one
// identical to the previous. Nothing is ever transmitted back over WiFi;
// diagnostics go to USB Serial only. The onboard LED flashes for each command
// applied from WiFi. The command watchdog (no valid command for
// CMD_TIMEOUT_MS -> stop) and a hang watchdog (loop() stuck -> reboot, which
// stops the wheels) replace the ones a separate controller would provide.
// Works on any ESP32 variant; only the UART pins differ (see config.h).
//
// The WiFi part is a copy of herover_esp32; a fix there likely belongs here
// too.

#include <ESPmDNS.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "drive.h"

#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #error "Copy secrets.example.h to secrets.h and fill in your WiFi credentials"
#endif

HardwareSerial Motors(1);
WiFiUDP udp;

char hostname[24];
bool netStarted = false;   // UDP socket + mDNS, set up on first connect
bool wasConnected = false;
uint32_t lastReconnectMs = 0;

// Diagnostics (USB only).
uint32_t nRx = 0, nApplied = 0, nBad = 0, nWrongId = 0;
uint32_t lastStatsMs = 0, lastStatsRx = 0;

bool ledLit = false;
uint32_t ledOnMs = 0;

// ---------------- status LED ----------------

void flashLed() {
#if USE_STATUS_LED
  digitalWrite(STATUS_LED_PIN, HIGH);
  ledLit = true;
  ledOnMs = millis();
#endif
}

void serviceLed() {
#if USE_STATUS_LED
  if (ledLit && millis() - ledOnMs >= LED_PULSE_MS) {
    digitalWrite(STATUS_LED_PIN, LOW);
    ledLit = false;
  }
#endif
}

// ---------------- parsing ----------------

bool parseId(const char* tok, long& id) {
  if (!tok) return false;
  char* end;
  id = strtol(tok, &end, 10);
  return end != tok && *end == '\0';
}

// Validate "CMD <id> <vx> <vy> <wz>" and apply it.
void handleDatagram(char* msg) {
  const char* SEP = " \t\r\n";
  char* cmd = strtok(msg, SEP);
  char* idTok = strtok(NULL, SEP);
  float v[3];

  long id;
  if (!cmd || strcmp(cmd, "CMD") != 0 || !parseId(idTok, id) ||
      !drive::parseFloatToken(strtok(NULL, SEP), v[0]) ||
      !drive::parseFloatToken(strtok(NULL, SEP), v[1]) ||
      !drive::parseFloatToken(strtok(NULL, SEP), v[2]) ||
      strtok(NULL, SEP) != NULL) {
    nBad++;
    return;
  }
  if (id != ROBOT_ID) {
    nWrongId++;
    return;
  }
  drive::command(v[0], v[1], v[2]);
  nApplied++;
  flashLed();
}

void pollUdp() {
  int size;
  while ((size = udp.parsePacket()) > 0) {
    nRx++;
    char buf[96];
    if (size >= (int)sizeof(buf)) {  // oversize: drop (the rest is discarded by the next parsePacket)
      nBad++;
      continue;
    }
    const int len = udp.read(buf, sizeof(buf) - 1);
    if (len <= 0) {
      nBad++;
      continue;
    }
    buf[len] = '\0';
    handleDatagram(buf);
  }
}

// ---------------- WiFi ----------------

void setupWiFi() {
  snprintf(hostname, sizeof(hostname), "herover-%d", ROBOT_ID);
  WiFi.setHostname(hostname);  // before mode()/begin() so DHCP announces it
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);        // modem sleep delays inbound packets by ~100 ms+
#if USE_STATIC_IP
  WiFi.config(IPAddress(STATIC_IP), IPAddress(STATIC_GATEWAY),
              IPAddress(STATIC_SUBNET));
#endif
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("herover_esp32_direct id %d: connecting to '%s'\n", ROBOT_ID,
                WIFI_SSID);
}

void serviceWiFi() {
  const bool connected = WiFi.status() == WL_CONNECTED;
  const uint32_t now = millis();

  if (connected && !wasConnected) {
    Serial.printf("WiFi up: %s  ip %s  udp port %d\n", hostname,
                  WiFi.localIP().toString().c_str(), UDP_PORT);
    if (!netStarted) {
      // Bound to INADDR_ANY, so the socket survives reconnects.
      udp.begin(UDP_PORT);
      if (!MDNS.begin(hostname)) Serial.println("mDNS start failed");
      netStarted = true;
    }
  } else if (!connected && wasConnected) {
    Serial.println("WiFi lost, reconnecting");
    lastReconnectMs = now;
  }
  // Belt and braces: auto-reconnect occasionally gives up (e.g. AP reboot).
  if (!connected && now - lastReconnectMs > 10000) {
    WiFi.reconnect();
    lastReconnectMs = now;
  }
  wasConnected = connected;
}

void printStats() {
  const uint32_t now = millis();
  if (now - lastStatsMs < 5000) return;
  lastStatsMs = now;
  if (nRx == lastStatsRx) return;  // quiet while idle
  lastStatsRx = nRx;
  Serial.printf("rx %lu  applied %lu  bad %lu  wrong_id %lu\n",
                (unsigned long)nRx, (unsigned long)nApplied,
                (unsigned long)nBad, (unsigned long)nWrongId);
}

// ---------------- setup / loop ----------------

void setup() {
  Serial.begin(115200);  // USB: diagnostics + bench commands
#if USE_STATUS_LED
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);
#endif
  Motors.begin(DXL_BAUD, SERIAL_8N1, DXL_RX_PIN, DXL_TX_PIN);
  setupWiFi();
  drive::begin(Motors);  // stops the wheels at once, then ~2 s of motor setup; WiFi connects meanwhile
}

void loop() {
  serviceWiFi();
  if (netStarted) pollUdp();
  drive::service();
  serviceLed();
  printStats();
  delay(1);  // let the idle task run (single-core C3/C6); lwIP queues datagrams meanwhile
}
