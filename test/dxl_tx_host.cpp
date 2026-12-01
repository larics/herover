// Host harness for firmware/herover_uno/dxl_tx.h, built and run by
// test_dxl_tx.py. Prints one "name HEX HEX ..." line per case.
#include <cstdio>

#include "dxl_tx.h"

static void dump(const char* name, const uint8_t* p, size_t n) {
  std::printf("%s", name);
  for (size_t i = 0; i < n; i++) std::printf(" %02X", p[i]);
  std::printf("\n");
}

int main() {
  uint8_t out[DXL_MAX_PACKET];

  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  const uint16_t crc = dxlCrc(check, sizeof(check));
  const uint8_t crc_bytes[] = {(uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF)};
  dump("crc_check", crc_bytes, 2);

  // e-manual Write example: Goal Position (116) = 512 on ID 1.
  const uint8_t write_body[] = {0x03, 0x74, 0x00, 0x00, 0x02, 0x00, 0x00};
  dump("write_example", out, dxlBuildPacket(out, 1, write_body, sizeof(write_body)));

  // e-manual Sync Write example: Goal Position, ID 1 = 150, ID 2 = 170.
  const uint8_t ex_ids[] = {1, 2};
  const int32_t ex_vals[] = {150, 170};
  dump("sync_example", out, dxlBuildSyncWrite32(out, 116, ex_ids, ex_vals, 2));

  // What herover_uno sends: Goal Velocity to the four wheels, some negative.
  const uint8_t ids[] = {3, 4, 1, 2};
  const int32_t vals[] = {197, -197, -1, 0};
  dump("sync_velocity", out, dxlBuildSyncWrite32(out, 104, ids, vals, 4));

  const uint8_t one = 1;
  dump("torque_on", out, dxlBuildBroadcastWrite(out, 64, &one, 1));

  // FF FF FD inside the parameters must get an extra FD.
  const uint8_t stuff_body[] = {0x03, 0x00, 0x00, 0xFF, 0xFF, 0xFD, 0x01};
  dump("stuffing", out, dxlBuildPacket(out, DXL_BROADCAST_ID, stuff_body, sizeof(stuff_body)));

  // Too many motors for the buffer: refused, not overrun.
  uint8_t many_ids[20] = {0};
  int32_t many_vals[20] = {0};
  std::printf("too_big %u\n",
              (unsigned)dxlBuildSyncWrite32(out, 104, many_ids, many_vals, 20));
  return 0;
}
