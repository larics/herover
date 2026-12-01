// Send-only DYNAMIXEL Protocol 2.0 packets, for the boards that drive the
// motors without listening: herover_uno and herover_esp32_direct.
//
// SEND-ONLY RULE. The board drives the motors' DATA line straight from its TX
// pin and never listens. Only build packets that no motor answers:
//   - a Write (or any instruction except Ping, Sync Read and Bulk Read) to the
//     broadcast ID 0xFE, and
//   - a Sync Write.
// A packet addressed to one motor makes that motor answer on the same wire
// while the board's TX pin holds it high. Hence the public builders below
// only produce broadcast and sync writes.
//
// Pure C++ (no Arduino headers), so test/test_dxl_tx.py compiles and checks it
// on the host. Byte-identical copies live in herover_uno_motor_test,
// herover_esp32_direct and herover_esp32_motor_test (an Arduino sketch cannot
// include files from another sketch folder); test/test_firmware_sync.py
// checks that they match. Edit this one, then copy it over the others.
#pragma once

#include <stddef.h>
#include <stdint.h>

#define DXL_BROADCAST_ID    0xFE
#define DXL_INST_WRITE      0x03
#define DXL_INST_SYNC_WRITE 0x83

// XL430 control table (X-series, Protocol 2.0).
#define DXL_ADDR_OPERATING_MODE 11   // EEPROM, 1 byte: written only with torque off
#define DXL_ADDR_TORQUE_ENABLE  64   // RAM, 1 byte
#define DXL_ADDR_LED            65   // RAM, 1 byte: 1 = on
#define DXL_ADDR_GOAL_VELOCITY  104  // RAM, 4 bytes, signed
#define DXL_OP_VELOCITY         1
#define DXL_VELOCITY_UNIT_RPM   0.229f

// Room for the largest packet built here: a sync write of 4-byte values to
// four motors is 34 bytes, plus any byte stuffing.
#define DXL_MAX_PACKET 64

// CRC-16 of Protocol 2.0: polynomial 0x8005, initial value 0, MSB first.
inline uint16_t dxlCrc(const uint8_t* data, size_t n, uint16_t crc = 0) {
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005)
                           : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

// Frames instruction + parameters (`body`, n bytes, unstuffed) for motor `id`
// into out[DXL_MAX_PACKET]: header, id, length, stuffed body, CRC. Returns
// the packet length, or 0 if it does not fit.
//
// Byte stuffing: wherever FF FF FD occurs in the body, an extra FD follows it,
// so the receiver never mistakes data for a header. Length and CRC cover the
// stuffed body.
//
// Firmware must only pass DXL_BROADCAST_ID here (see the rule above); the id
// parameter lets the host test compare against the e-manual's examples.
inline size_t dxlBuildPacket(uint8_t* out, uint8_t id, const uint8_t* body,
                             size_t n) {
  size_t len = 7;  // header (4) + id (1) + length (2)
  for (size_t i = 0; i < n; i++) {
    if (len + 1 + 2 > DXL_MAX_PACKET) return 0;
    out[len++] = body[i];
    if (i >= 2 && body[i - 2] == 0xFF && body[i - 1] == 0xFF &&
        body[i] == 0xFD) {
      if (len + 1 + 2 > DXL_MAX_PACKET) return 0;
      out[len++] = 0xFD;
    }
  }
  const uint16_t length_field = (uint16_t)(len - 7 + 2);  // body + CRC
  out[0] = 0xFF;
  out[1] = 0xFF;
  out[2] = 0xFD;
  out[3] = 0x00;
  out[4] = id;
  out[5] = (uint8_t)(length_field & 0xFF);
  out[6] = (uint8_t)(length_field >> 8);
  const uint16_t crc = dxlCrc(out, len);
  out[len++] = (uint8_t)(crc & 0xFF);
  out[len++] = (uint8_t)(crc >> 8);
  return len;
}

// Write n bytes at control table address addr on every motor on the bus.
// Broadcast, so no motor answers.
inline size_t dxlBuildBroadcastWrite(uint8_t* out, uint16_t addr,
                                     const uint8_t* data, size_t n) {
  uint8_t body[DXL_MAX_PACKET];
  if (3 + n > sizeof(body)) return 0;
  size_t k = 0;
  body[k++] = DXL_INST_WRITE;
  body[k++] = (uint8_t)(addr & 0xFF);
  body[k++] = (uint8_t)(addr >> 8);
  for (size_t i = 0; i < n; i++) body[k++] = data[i];
  return dxlBuildPacket(out, DXL_BROADCAST_ID, body, k);
}

// Sync Write of one 4-byte value per motor at address addr: values[i] goes to
// ids[i]. One packet for all motors, so they all change at once; no motor
// answers.
inline size_t dxlBuildSyncWrite32(uint8_t* out, uint16_t addr,
                                  const uint8_t* ids, const int32_t* values,
                                  uint8_t count) {
  uint8_t body[DXL_MAX_PACKET];
  if (5 + 5 * (size_t)count > sizeof(body)) return 0;
  size_t k = 0;
  body[k++] = DXL_INST_SYNC_WRITE;
  body[k++] = (uint8_t)(addr & 0xFF);
  body[k++] = (uint8_t)(addr >> 8);
  body[k++] = 4;  // data length per motor, low byte
  body[k++] = 0;  //                         high byte
  for (uint8_t i = 0; i < count; i++) {
    const uint32_t v = (uint32_t)values[i];  // two's complement, little-endian
    body[k++] = ids[i];
    body[k++] = (uint8_t)(v & 0xFF);
    body[k++] = (uint8_t)((v >> 8) & 0xFF);
    body[k++] = (uint8_t)((v >> 16) & 0xFF);
    body[k++] = (uint8_t)((v >> 24) & 0xFF);
  }
  return dxlBuildPacket(out, DXL_BROADCAST_ID, body, k);
}
