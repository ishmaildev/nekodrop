// SPDX-License-Identifier: GPL-2.0-only
#include "PcieDma8812a.h"

#include <chrono>

#include "PcieDmaUtil.h"
#include "PcieTransport.h"

namespace devourer {

using namespace pcie_8812a;

namespace {

/* Linux rtlwifi/rtl8821ae/reg.h */
constexpr uint16_t REG_CR = 0x0100;
constexpr uint16_t REG_HIMR = 0x00B0;
constexpr uint16_t REG_HISR = 0x00B4;
constexpr uint16_t REG_HIMRE = 0x00B8;
constexpr uint16_t REG_HISRE = 0x00BC;
constexpr uint16_t REG_MCUTST_1 = 0x01C0;
constexpr uint16_t REG_RXPKT_NUM = 0x0284;
constexpr uint16_t REG_RXDMA_CONTROL = REG_RXPKT_NUM + 2;
constexpr uint8_t RXDMA_PAUSE = 1u << 2;
constexpr uint16_t REG_PCIE_CTRL = 0x0300; /* doorbell; +1 pauses each queue */
constexpr uint16_t REG_INT_MIG = 0x0304;
constexpr uint16_t REG_RX_DESA = 0x0340;
/* By Queue; 0 = no such ring. */
constexpr uint16_t REG_TX_DESA[] = {0x0338, 0x0330, 0x0328, 0x0320,
                                    0x0308, 0,      0x0318, 0x0310};

/* ponytail: one frame per 2 KiB slot and no larger path. nekodrop sends
 * MTU-sized frames only; add a spanning path if A-MSDU transmit arrives. */
constexpr uint32_t kTxSlots = 32;
constexpr size_t kTxSlotBytes = 2048;
constexpr uint32_t kRxSlots = 128;
/* The longest VHT MPDU (11454) plus its PHY status. The stride leaves room in
 * front of each buffer for the header rx_take() writes there. */
constexpr size_t kRxBufBytes = 11520;
constexpr size_t kRxHeadroom = 32;
constexpr size_t kRxStride = kRxHeadroom + kRxBufBytes;

constexpr size_t kTxRingBytes = kTxSlots * kTxDescBytes; /* 2 KiB: 256-aligned */
constexpr size_t kRxDescOff = 8 * kTxRingBytes;
constexpr size_t kTxBufOff = kRxDescOff + kRxSlots * kRxDescBytes;
constexpr size_t kRxBufOff = kTxBufOff + 8 * kTxSlots * kTxSlotBytes;
constexpr size_t kSlabBytes = kRxBufOff + kRxSlots * kRxStride;
/* Windows hands out one contiguous run of at most 2 MiB. */
static_assert(kSlabBytes <= size_t{2} << 20);
static_assert(kRxBufOff % 64 == 0 && kRxBufBytes <= kRxLengthMask);

constexpr size_t tx_buf_off(int queue, uint32_t i) {
  return kTxBufOff + (static_cast<size_t>(queue) * kTxSlots + i) * kTxSlotBytes;
}
constexpr size_t rx_buf_off(uint32_t i) {
  return kRxBufOff + i * kRxStride + kRxHeadroom;
}

} /* namespace */

size_t PcieDma8812a::slab_bytes() const { return kSlabBytes; }

Words PcieDma8812a::tx_desc(int queue, uint32_t i) const {
  return reinterpret_cast<Words>(_va + queue * kTxRingBytes + i * kTxDescBytes);
}

Words PcieDma8812a::rx_desc(uint32_t i) const {
  return reinterpret_cast<Words>(_va + kRxDescOff + i * kRxDescBytes);
}

void PcieDma8812a::arm_rx(uint32_t i) {
  rx_give(rx_desc(i), _bus + static_cast<uint32_t>(rx_buf_off(i)),
          static_cast<uint32_t>(kRxBufBytes), i == kRxSlots - 1);
}

bool PcieDma8812a::attach(const DmaSlab &slab) {
  if (slab.chunk_bytes != 0 || slab.head_bytes != 0) {
    _logger->error("PcieDma8812a: a chunked DMA slab is not supported");
    return false;
  }
  _va = slab.va;
  _bus = static_cast<uint32_t>(slab.iova(0));
  return true;
}

void PcieDma8812a::setup_rings() {
  /* Hold the engine while the rings change, and keep every interrupt masked:
   * nothing in Windows would answer one. */
  _t.mmio_write<uint8_t>(REG_PCIE_CTRL + 1, 0xFF);
  _t.mmio_write<uint32_t>(REG_HIMR, 0);
  _t.mmio_write<uint32_t>(REG_HIMRE, 0);
  _t.mmio_write<uint32_t>(REG_HISR, 0xFFFFFFFF);
  _t.mmio_write<uint32_t>(REG_HISRE, 0xFFFFFFFF);

  for (int q = 0; q < kQueues; q++) {
    if (!REG_TX_DESA[q])
      continue;
    const uint32_t ring = _bus + static_cast<uint32_t>(q * kTxRingBytes);
    for (uint32_t i = 0; i < kTxSlots; i++)
      tx_reset(tx_desc(q, i), ring + static_cast<uint32_t>(
                                         (i + 1) % kTxSlots * kTxDescBytes));
    _tx_next[q] = 0;
    _t.mmio_write<uint32_t>(REG_TX_DESA[q], ring);
  }
  _untold = 0;
  for (uint32_t i = 0; i < kRxSlots; i++)
    arm_rx(i);
  _rx_next = 0;
  _t.mmio_write<uint32_t>(REG_RX_DESA, _bus + static_cast<uint32_t>(kRxDescOff));

  _t.mmio_write<uint8_t>(REG_PCIE_CTRL + 3, 0x77);
  _t.mmio_write<uint32_t>(REG_INT_MIG, 0);
  _t.mmio_write<uint32_t>(REG_MCUTST_1, 0);

  /* Release both pauses; the MAC's own TX/RX enables are still off. */
  _t.mmio_write<uint8_t>(
      REG_RXDMA_CONTROL,
      static_cast<uint8_t>(_t.mmio_read<uint8_t>(REG_RXDMA_CONTROL) &
                           ~RXDMA_PAUSE));
  _t.mmio_write<uint8_t>(REG_PCIE_CTRL + 1, 0);
  _logger->info("PcieDma8812a: rings programmed (RX {} slots @ 0x{:x})",
                kRxSlots, _bus + kRxDescOff);
}

std::vector<DmaQuiesceOp> PcieDma8812a::quiesce_ops() const {
  /* 32-bit forms of Linux's pause (0x286[2], 0x301 = 0xFF), then the DMA
   * enables in REG_CR, so nothing writes into pages about to be freed. */
  return {{REG_RXPKT_NUM, uint32_t{RXDMA_PAUSE} << 16, /*set=*/true},
          {REG_PCIE_CTRL, 0xFF00u, /*set=*/true},
          {REG_CR, 0x0Fu, /*set=*/false}};
}

int PcieDma8812a::tx_submit(uint8_t hint, uint8_t *buf, size_t len,
                            int timeout_ms) {
  (void)hint; /* USB addressing; the ring follows the descriptor's QSEL */
  if (len <= kTxHeaderBytes || len - kTxHeaderBytes > kTxSlotBytes) {
    _logger->error("PcieDma8812a: frame of {} bytes does not fit a slot", len);
    return -1;
  }
  const int q = queue_for_qsel(buf[5] & 0x1F);
  if (q == BEACON) /* completes on a latch, not on OWN; nothing here sends one */
    return -1;

  const uint32_t i = _tx_next[q];
  const Words d = tx_desc(q, i);
  if (chip_owns(d)) {
    /* Ring full. Tell the chip first, or this waits on its own frames. */
    tx_kick();
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 20);
    while (chip_owns(d)) {
      if (std::chrono::steady_clock::now() > deadline) {
        _logger->error("PcieDma8812a: TX queue {} full, no slot freed", q);
        return -1;
      }
      pcie_dma::sleep_us(20);
    }
  }
  std::atomic_thread_fence(std::memory_order_acquire);

  const size_t payload = len - kTxHeaderBytes;
  const size_t off = tx_buf_off(q, i);
  std::memcpy(_va + off, buf + kTxHeaderBytes, payload);
  tx_give(d, buf, static_cast<uint16_t>(payload),
          _bus + static_cast<uint32_t>(off));
  _tx_next[q] = (i + 1) % kTxSlots;
  _untold = static_cast<uint16_t>(_untold | (1u << q));
  if (!_kick_deferred)
    tx_kick();
  return static_cast<int>(len);
}

void PcieDma8812a::set_tx_kick_deferred(bool deferred) {
  _kick_deferred = deferred;
  if (!deferred)
    tx_kick();
}

bool PcieDma8812a::tx_kick() {
  if (!_untold)
    return false;
  std::atomic_thread_fence(std::memory_order_seq_cst);
  /* One queue per write, as rtl8821ae_tx_polling does. */
  for (int q = 0; q < kQueues; q++)
    if (_untold & (1u << q))
      _t.mmio_write<uint16_t>(REG_PCIE_CTRL, static_cast<uint16_t>(1u << q));
  _untold = 0;
  return true;
}

void PcieDma8812a::rx_loop(
    const std::function<void(const uint8_t *, int)> &on_data,
    const std::function<bool()> &should_stop) {
  _logger->info("PcieDma8812a: RX loop started (polling descriptors)");
  uint64_t taken = 0, dropped = 0;
  while (!should_stop()) {
    const Words d = rx_desc(_rx_next);
    if (chip_owns(d)) {
      pcie_dma::sleep_us(static_cast<unsigned>(_rx_poll_us));
      continue;
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    uint8_t *const header = _va + rx_buf_off(_rx_next) - kRxHeaderBytes;
    if (const size_t n = rx_take(d, header, kRxBufBytes)) {
      on_data(header, static_cast<int>(n));
      ++taken;
    } else {
      ++dropped;
    }
    arm_rx(_rx_next);
    _rx_next = (_rx_next + 1) % kRxSlots;
  }
  _logger->info("PcieDma8812a: RX loop exited ({} frames, {} bad lengths)",
                taken, dropped);
  if (taken)
    return;
  /* Nothing arrived: tell a deaf receiver (no good frames in the baseband
   * counters, low half = good CRC) from a receive engine that is stuck. */
  const auto reg = [this](uint16_t r) { return _t.mmio_read<uint32_t>(r); };
  _logger->warn("PcieDma8812a: nothing received. CR={:08x} RCR={:08x} "
                "RXPKT={:08x} PCIE={:08x} DESA={:08x} HISR={:08x} "
                "TRXDMA={:08x} desc0={:08x}",
                reg(REG_CR), reg(0x0608), reg(REG_RXPKT_NUM), reg(REG_PCIE_CTRL),
                reg(REG_RX_DESA), reg(REG_HISR), reg(0x010C), rx_desc(0)[0]);
  _logger->warn("PcieDma8812a: baseband frames CCK={:08x} OFDM={:08x} "
                "HT={:08x} VHT={:08x}",
                reg(0x0F04), reg(0x0F14), reg(0x0F10), reg(0x0F0C));
}

} /* namespace devourer */
