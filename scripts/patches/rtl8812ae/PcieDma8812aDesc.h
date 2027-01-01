// SPDX-License-Identifier: GPL-2.0-only
#pragma once

/* RTL8812AE ring descriptors: pre-HalMAC silicon, where a bit in the
 * descriptor itself says whether the chip or the host owns it. There are no
 * ring index registers. Layout follows Linux rtlwifi/rtl8821ae (trx.h).
 * No registers and no transport here, so it is tested without a card. */

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace devourer::pcie_8812a {

constexpr size_t kTxDescBytes = 64;   /* ring slot */
constexpr size_t kTxHeaderBytes = 40; /* what the HAL puts before a frame */
constexpr size_t kRxDescBytes = 32;
constexpr size_t kRxHeaderBytes = 24; /* what the HAL expects before one */

constexpr uint32_t kOwn = 1u << 31;
constexpr uint32_t kTxLastSegment = 1u << 26;
constexpr uint32_t kTxFirstSegment = 1u << 27;
constexpr uint32_t kRxEndOfRing = 1u << 30;
constexpr uint32_t kRxLengthMask = 0x3FFF;

using Words = volatile uint32_t *; /* x86: little-endian, DMA-coherent */

/* Which 20 MHz slice of its 80 MHz block a 5 GHz channel is, 0 = lowest. */
inline uint8_t slice_of_80(uint8_t channel) {
  return ((channel - (channel >= 149 ? 149 : 36)) / 4) & 3;
}
/* Its half of the 40 MHz pair: 1 = lower, 2 = upper (HAL_PRIME_CHNL_OFFSET_*) */
inline uint8_t primary_in_40(uint8_t channel) {
  return slice_of_80(channel) & 1 ? 2 : 1;
}
/* VHT_DATA_SC_* for a frame narrower than the 80 MHz block it is sent in. */
inline uint8_t data_sc_in_80(uint8_t channel, bool is_40) {
  constexpr uint8_t sc20[] = {4, 2, 1, 3};
  const uint8_t slice = slice_of_80(channel);
  return is_40 ? (slice < 2 ? 10 : 9) : sc20[slice];
}

inline bool chip_owns(const volatile uint32_t *d) { return (d[0] & kOwn) != 0; }

/* An idle slot. The chip may look ahead, so the link is valid from the start. */
inline void tx_reset(Words d, uint32_t next) {
  for (size_t i = 0; i < kTxDescBytes / 4; i++)
    d[i] = 0;
  d[12] = next;
}

/* `header` is the HAL's 40-byte descriptor. Its dword 7 carries the USB
 * checksum where this bus has the buffer length. OWN goes last. */
inline void tx_give(Words d, const uint8_t *header, uint16_t len, uint32_t buf) {
  uint32_t h[kTxHeaderBytes / 4];
  std::memcpy(h, header, sizeof(h));
  h[0] = (h[0] & ~kOwn) | kTxFirstSegment | kTxLastSegment;
  h[7] = (h[7] & 0xFFFF0000u) | len;
  for (size_t i = 0; i < kTxHeaderBytes / 4; i++)
    d[i] = h[i];
  d[10] = buf;
  std::atomic_thread_fence(std::memory_order_seq_cst);
  d[0] = h[0] | kOwn;
}

inline void rx_give(Words d, uint32_t buf, uint32_t buf_len, bool last) {
  const uint32_t d0 = (buf_len & kRxLengthMask) | (last ? kRxEndOfRing : 0);
  d[0] = d0;
  for (size_t i = 1; i < kRxDescBytes / 4; i++)
    d[i] = 0;
  d[6] = buf;
  std::atomic_thread_fence(std::memory_order_seq_cst);
  d[0] = d0 | kOwn;
}

/* A slot the chip gave back. Writes the 24-byte header the HAL parses to
 * `header`, which must sit right before the buffer; returns header + buffer
 * bytes used, or 0 for a length that cannot be right. */
inline size_t rx_take(const volatile uint32_t *d, uint8_t *header,
                      size_t buf_len) {
  const uint32_t d0 = d[0];
  const size_t packet = d0 & kRxLengthMask;
  const size_t used = packet + ((d0 >> 16) & 0xF) * 8 + ((d0 >> 24) & 0x3);
  if (packet == 0 || used > buf_len)
    return 0;
  uint32_t h[kRxHeaderBytes / 4];
  for (size_t i = 0; i < kRxHeaderBytes / 4; i++)
    h[i] = d[i];
  std::memcpy(header, h, sizeof(h));
  return kRxHeaderBytes + used;
}

/* Hardware queues, in rtlwifi's order: also the doorbell bit of each. */
enum Queue : int { BK = 0, BE = 1, VI = 2, VO = 3, BEACON = 4, MGMT = 6, HIGH = 7 };

/* From the descriptor's QSEL: a TID, or 0x10 beacon, 0x11 high, 0x12 mgmt. */
inline int queue_for_qsel(uint8_t qsel) {
  constexpr int kByTid[8] = {BE, BK, BK, BE, VI, VI, VO, VO};
  switch (qsel) {
  case 0x10: return BEACON;
  case 0x11: return HIGH;
  case 0x12: return MGMT;
  default: return kByTid[qsel & 7];
  }
}

} /* namespace devourer::pcie_8812a */
