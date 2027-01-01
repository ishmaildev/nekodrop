// SPDX-License-Identifier: GPL-2.0-only
#pragma once

/* RTL8812AE frame plane: Linux rtlwifi's OWN-bit rings (not the 88xx
 * buffer-descriptor engine). Both completions are read from memory, so neither
 * direction polls a register. */

#include "PcieDma8812aDesc.h"
#include "PcieDmaPlane.h"
#include "logger.h"

namespace devourer {

class PcieTransport;

class PcieDma8812a final : public IPcieDmaPlane {
public:
  PcieDma8812a(PcieTransport &t, Logger_t logger, int rx_poll_us)
      : _t(t), _logger(std::move(logger)), _rx_poll_us(rx_poll_us) {}

  const char *name() const override { return "8812a-own"; }
  size_t slab_bytes() const override;
  bool attach(const DmaSlab &slab) override;
  void setup_rings() override;
  std::vector<DmaQuiesceOp> quiesce_ops() const override;
  int tx_submit(uint8_t hint, uint8_t *buf, size_t len, int timeout_ms) override;
  void set_tx_kick_deferred(bool deferred) override;
  bool tx_kick() override;
  void rx_loop(const std::function<void(const uint8_t *, int)> &on_data,
               const std::function<bool()> &should_stop) override;

private:
  static constexpr int kQueues = 8; /* indexed by pcie_8812a::Queue; 5 unused */

  pcie_8812a::Words tx_desc(int queue, uint32_t i) const;
  pcie_8812a::Words rx_desc(uint32_t i) const;
  void arm_rx(uint32_t i);

  PcieTransport &_t;
  Logger_t _logger;
  int _rx_poll_us;
  uint8_t *_va = nullptr;
  uint32_t _bus = 0;
  uint32_t _tx_next[kQueues] = {};
  uint32_t _rx_next = 0;
  uint16_t _untold = 0; /* doorbell bits owed to the chip */
  bool _kick_deferred = false;
};

} /* namespace devourer */
