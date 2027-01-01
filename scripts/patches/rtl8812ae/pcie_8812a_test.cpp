// SPDX-License-Identifier: GPL-2.0-only
/* Checks, without hardware, the descriptors an RTL8812AE reads and writes.
 * Expected bits come from Linux rtlwifi/rtl8821ae/trx.h. */
#include <cstdio>
#include <cstring>
#include <vector>

#include "PcieDma8812aDesc.h"
#include "PeerSlots.h"

namespace {

using namespace devourer::pcie_8812a;

int failures = 0;

void expect(bool condition, const char *what) {
  std::printf("%s  %s\n", condition ? "ok  " : "FAIL", what);
  if (!condition) failures++;
}

void check_tx() {
  alignas(256) uint32_t ring[2 * kTxDescBytes / 4];
  std::memset(ring, 0xFF, sizeof(ring));
  tx_reset(ring, 0x1040);
  tx_reset(ring + 16, 0x1000);
  expect(!chip_owns(ring), "a reset slot belongs to the host");
  expect(ring[12] == 0x1040 && ring[28] == 0x1000, "slots link in a circle");

  /* As the HAL builds it for USB: OWN and LAST set, FIRST clear, a checksum
   * in dword 7[15:0]. */
  uint8_t header[kTxHeaderBytes] = {};
  const uint32_t dword0 = (1u << 31) | (1u << 26) | (40u << 16) | 1500;
  const uint32_t dword7 = 0x1200BEEF;
  const uint32_t dword9 = 0xA5A5A5A5;
  std::memcpy(header, &dword0, 4);
  std::memcpy(header + 28, &dword7, 4);
  std::memcpy(header + 36, &dword9, 4);
  tx_give(ring, header, 1500, 0x2000);
  expect(ring[0] == ((1u << 31) | (1u << 27) | (1u << 26) | (40u << 16) | 1500),
         "a sent frame is owned by the chip, first and last segment");
  expect(ring[7] == (0x12000000u | 1500), "buffer length replaces the checksum");
  expect(ring[9] == dword9 && ring[10] == 0x2000, "rate words kept, buffer set");
  expect(ring[12] == 0x1040, "sending keeps the link");
  ring[0] &= ~kOwn; /* the chip, when it has fetched the frame */
  expect(!chip_owns(ring), "the slot is free once the chip clears OWN");
}

void check_rx() {
  alignas(256) uint32_t d[kRxDescBytes / 4];
  std::memset(d, 0xFF, sizeof(d));
  rx_give(d, 0x3020, 11520, false);
  expect(d[0] == ((1u << 31) | 11520) && d[6] == 0x3020 && d[7] == 0,
         "an armed buffer carries its length and address");
  rx_give(d, 0x3020, 11520, true);
  expect(d[0] == ((1u << 31) | (1u << 30) | 11520), "the last one ends the ring");

  /* The chip's answer: 100 bytes, 4x8 bytes of PHY status, shift 2. */
  d[0] = (1u << 26) | (2u << 24) | (4u << 16) | 100;
  d[3] = 0x0C;
  d[5] = 0x11223344; /* TSF, the last word the HAL reads */
  uint8_t slot[kRxHeaderBytes + 256];
  std::memset(slot, 0x77, sizeof(slot));
  const size_t n = rx_take(d, slot, 11520);
  uint32_t first = 0, tsf = 0;
  std::memcpy(&first, slot, 4);
  std::memcpy(&tsf, slot + 20, 4);
  expect(n == 24 + 32 + 2 + 100, "length is header, status, shift and packet");
  expect(first == d[0] && tsf == d[5], "the HAL's header is in front");
  expect(slot[24] == 0x77, "the received bytes are untouched");

  d[0] = 0;
  expect(rx_take(d, slot, 11520) == 0, "an empty packet is dropped");
  d[0] = (15u << 16) | 11500;
  expect(rx_take(d, slot, 11520) == 0, "a length past the buffer is dropped");
}

void check_queues() {
  expect(queue_for_qsel(0x12) == 6 && queue_for_qsel(0x11) == 7 &&
             queue_for_qsel(0x10) == 4,
         "management, high and beacon queues");
  expect(queue_for_qsel(0) == 1 && queue_for_qsel(1) == 0 &&
             queue_for_qsel(5) == 2 && queue_for_qsel(6) == 3,
         "TIDs map to their access category");
}

void check_slices() {
  constexpr uint8_t lowest[] = {36, 52, 100, 116, 132, 149, 165};
  constexpr uint8_t sc20[] = {4, 2, 1, 3}; /* lowest, lower, upper, upperst */
  bool ok = true;
  for (const uint8_t first : lowest)
    for (uint8_t i = 0; i < 4; i++) {
      const uint8_t ch = static_cast<uint8_t>(first + 4 * i);
      ok = ok && data_sc_in_80(ch, false) == sc20[i] &&
           data_sc_in_80(ch, true) == (i < 2 ? 10 : 9) &&
           primary_in_40(ch) == (i % 2 ? 2 : 1);
    }
  expect(ok, "each 5 GHz channel names its slice of the 80 MHz block");
}

/* A phone's timing frame: `left_tu` until the next slot, its window count. */
std::vector<uint8_t> timing(uint8_t from, uint8_t left_tu, uint16_t window) {
  std::vector<uint8_t> f(40, 0);
  const uint8_t awdl[] = {0x7f, 0x00, 0x17, 0xf2, 0x08};
  f[0] = 0xd0;
  std::memset(&f[10], from, 6);
  std::memcpy(&f[24], awdl, 5);
  const size_t sync = f.size();
  f.resize(sync + 3 + 33);
  f[sync] = 4;
  f[sync + 1] = 33;
  f[sync + 4] = left_tu;
  f[sync + 32] = static_cast<uint8_t>(window);
  f[sync + 33] = static_cast<uint8_t>(window >> 8);
  const uint8_t channels[16] = {44, 44, 44, 44, 48, 48, 48, 48,
                                6,  44, 0,  149, 48, 48, 48, 48};
  const uint8_t list[] = {18, 38, 0, 15, 3, 0, 3, 0, 0};
  f.insert(f.end(), list, list + sizeof(list));
  for (const uint8_t ch : channels) {
    f.push_back(ch);
    f.push_back(128);
  }
  return f;
}

void check_turns() {
  constexpr int64_t slot = PeerSlots::kSlotUs, t = 1'000'000'000;
  PeerSlots slots;
  const uint8_t phone[6] = {4, 4, 4, 4, 4, 4};
  slots.heard(timing(4, 40, 4 * 19), t);
  expect(slots.channel(t, 44) == 44, "a phone that sends nothing is not followed");
  slots.sends_to_us(phone);
  /* 24 TU into slot 19, which is slot 3 of the third round */
  slots.heard(timing(4, 40, 4 * 19), t);
  slots.heard(timing(9, 64, 4 * 4), t);
  const int64_t next = t + 40 * 1024;
  expect(slots.channel(t, 44) == 44 && slots.channel(next - 1, 44) == 44 &&
             slots.channel(next, 44) == 48 &&
             slots.channel(next + 4 * slot - 1, 44) == 48,
         "the turn to 48 starts and ends with its slots");
  expect(slots.channel(next + 4 * slot, 44) == 44 &&
             slots.channel(next + 6 * slot, 44) == 44 &&
             slots.channel(next + 7 * slot, 44) == 44,
         "2.4 GHz, idle and far slots stay on the tuned channel");
  expect(slots.channel(next, 149) == 149, "44 and 48 are not in the block of 149");
  expect(slots.channel(t + PeerSlots::kStaleUs, 44) == 44,
         "a phone that went quiet is not followed");
  auto cut = timing(4, 40, 0);
  cut.resize(cut.size() - 1);
  slots.heard(cut, t + 1);
  slots.heard(timing(4, 65, 0), t + 1);
  expect(slots.channel(next, 44) == 48, "damaged timing frames are ignored");
}

} // namespace

int main() {
  check_slices();
  check_turns();
  check_tx();
  check_rx();
  check_queues();
  return failures ? 1 : 0;
}
