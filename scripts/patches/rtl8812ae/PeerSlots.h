// SPDX-License-Identifier: GPL-2.0-only
#pragma once

/* Where the phone sending to us is right now. It spends half of a transfer on
 * the channel beside ours (44 and 48), inside the 80 MHz block the card hears,
 * but it listens for an ACK or CTS only on its own 20 MHz. In two recordings
 * 2220 of the 2229 frames that never arrived were lost around those turns.
 * Its AWDL frames say which of 16 slots is running and the channel of each. */

#include <cstdint>
#include <cstring>
#include <mutex>
#include <span>

#include "PcieDma8812aDesc.h"

namespace devourer::pcie_8812a {

class PeerSlots {
public:
  static constexpr int64_t kSlotUs = 64 * 1024; /* four windows of 16 TU */
  static constexpr int64_t kStaleUs = 3'000'000;

  /* `sender` sent us data: its turns are the ones to follow. */
  void sends_to_us(const uint8_t *sender) {
    const std::lock_guard<std::mutex> lock(_mutex);
    if (std::memcmp(_peer, sender, 6) == 0) return;
    std::memcpy(_peer, sender, 6);
    _heard_us = -kStaleUs;
  }

  /* Any received frame; only the followed phone's timing frames count. */
  void heard(std::span<const uint8_t> f, int64_t now_us) {
    static constexpr uint8_t kAwdl[] = {0x7f, 0x00, 0x17, 0xf2, 0x08};
    if (f.size() < 40 || f[0] != 0xd0 || std::memcmp(&f[24], kAwdl, 5) != 0)
      return;
    const uint8_t *sync = nullptr, *list = nullptr;
    for (size_t i = 40; i + 3 <= f.size();) {
      const size_t n = f[i + 1] | size_t{f[i + 2]} << 8;
      if (i + 3 + n > f.size()) break;
      if (f[i] == 4 && n >= 33) sync = &f[i + 3];
      /* 16 slots, each a channel number and its operating class */
      if (f[i] == 18 && n >= 6 + 32 && f[i + 4] == 3) list = &f[i + 3 + 6];
      i += 3 + n;
    }
    if (!sync || !list) return;
    const int64_t left = (sync[1] | sync[2] << 8) * int64_t{1024};
    if (left > kSlotUs) return;
    const std::lock_guard<std::mutex> lock(_mutex);
    if (std::memcmp(_peer, &f[10], 6) != 0) return;
    _heard_us = now_us;
    _slot_began_us = now_us - (kSlotUs - left);
    _slot = (sync[29] | sync[30] << 8) / 4; /* counted in 16 TU windows */
    for (size_t n = 0; n < 16; n++) _channels[n] = list[2 * n];
  }

  /* The phone's channel if it is in the 80 MHz block of `tuned`, else `tuned` */
  uint8_t channel(int64_t now_us, uint8_t tuned) const {
    const std::lock_guard<std::mutex> lock(_mutex);
    if (now_us - _heard_us >= kStaleUs) return tuned;
    const int64_t slot = _slot + (now_us - _slot_began_us) / kSlotUs;
    const uint8_t on = _channels[slot % 16];
    const int first = tuned - 4 * slice_of_80(tuned);
    return on >= first && on <= first + 12 && (on - first) % 4 == 0 ? on
                                                                    : tuned;
  }

private:
  mutable std::mutex _mutex;
  uint8_t _peer[6] = {};
  uint8_t _channels[16] = {};
  int64_t _heard_us = -kStaleUs, _slot_began_us = 0, _slot = 0;
};

} /* namespace devourer::pcie_8812a */
