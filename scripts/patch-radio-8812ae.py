# Applies nekodrop's RTL8812AE (10EC:8812) PCIe port to the pinned devourer
# sources before they are built (upstream/devourer, the commit fetch-deps.ps1
# pins). Usage: python patch-radio-8812ae.py <winawdl folder>
#
# devourer drives this die (Jaguar1, Wi-Fi 5/ac, 2T2R) over USB only. The PCIe
# card keeps its PHY, RF, calibration and firmware, and differs in:
#
# - the frame plane: OWN-bit descriptor rings, not the 88xx buffer-descriptor
#   engine (new files, from patches/rtl8812ae);
# - the MAC bring-up: PCI power sequence, page layout and queue map, ported
#   from Linux rtlwifi/rtl8821ae, with the USB-only writes left out;
# - the EFUSE: another MAC-address offset and RFE fallback.
#
# Every HAL change but the delay fix is gated on !is_usb(), and only PCI id 8812
# selects the new plane. Bring-up, receive and low-rate transmit (probe
# requests answered on channels 1, 44 and 149) work on a card, and
# photos up to 2.4 MB arrived from an iPhone, slowly. Sending files is untested.
#
# Idempotent. Run after patch-radio-c821.py and before the RTL8851BU patches.
# Exits non-zero when the source no longer matches.

import pathlib
import shutil
import sys

if len(sys.argv) != 2:
    print('Usage: python patch-radio-8812ae.py <winawdl folder>', file=sys.stderr)
    sys.exit(2)

root = pathlib.Path(sys.argv[1])
dev = root / 'upstream' / 'devourer'
new_files = pathlib.Path(__file__).resolve().parent / 'patches' / 'rtl8812ae'

RADIO_CMAKE = root / 'radio' / 'CMakeLists.txt'
CMAKE = dev / 'CMakeLists.txt'
RADIO = root / 'radio' / 'winawdl_radio.cpp'
TRANSPORT = dev / 'src' / 'PcieTransport.cpp'
DRIVER = dev / 'src' / 'WiFiDriver.cpp'
HAL = dev / 'src' / 'jaguar1' / 'HalModule.cpp'
BW = dev / 'src' / 'jaguar1' / 'RadioManagementModule.cpp'
DEVICE = dev / 'src' / 'jaguar1' / 'RtlJaguarDevice.cpp'
HAL_H = dev / 'src' / 'jaguar1' / 'HalModule.h'
EEPROM = dev / 'src' / 'jaguar1' / 'EepromManager.cpp'
FIRMWARE = dev / 'src' / 'jaguar1' / 'FirmwareManager.cpp'

EDITS = [
    (RADIO_CMAKE, 'Jaguar1 enabled', '''foreach(chip JAGUAR1 8814 ''', '''foreach(chip 8814 '''),
    (RADIO_CMAKE, 'Jaguar1 option', '''set(DEVOURER_PCIE ON CACHE BOOL "" FORCE)
''', '''# RTL8812AE (Jaguar1) on its own OWN-bit ring plane.
set(DEVOURER_JAGUAR1 ON CACHE BOOL "" FORCE)
set(DEVOURER_PCIE ON CACHE BOOL "" FORCE)
'''),
    (RADIO_CMAKE, 'descriptor test', '''add_executable(dma_address_test tests/dma_address_test.cpp)
''', '''add_executable(pcie_8812a_test tests/pcie_8812a_test.cpp)
target_compile_features(pcie_8812a_test PRIVATE cxx_std_20)
target_include_directories(pcie_8812a_test PRIVATE
    "${WINAWDL_ROOT}/upstream/devourer/src")
if(MSVC)
    target_compile_options(pcie_8812a_test PRIVATE /W4 /WX)
endif()

add_executable(dma_address_test tests/dma_address_test.cpp)
'''),

    (CMAKE, 'plane sources', '''    if(DEVOURER_KESTREL)
        target_sources(devourer PRIVATE src/PcieDmaAx.cpp src/PcieDmaAx.h)
    endif()
''', '''    if(DEVOURER_KESTREL)
        target_sources(devourer PRIVATE src/PcieDmaAx.cpp src/PcieDmaAx.h)
    endif()
    if(DEVOURER_JAGUAR1)
        target_sources(devourer PRIVATE src/PcieDma8812a.cpp
            src/PcieDma8812a.h src/PcieDma8812aDesc.h)
    endif()
'''),

    (TRANSPORT, 'plane include', '''#if defined(DEVOURER_HAVE_KESTREL)
#include "PcieDmaAx.h"
#endif
''', '''#if defined(DEVOURER_HAVE_KESTREL)
#include "PcieDmaAx.h"
#endif
#if defined(DEVOURER_HAVE_JAGUAR1)
#include "PcieDma8812a.h"
#endif
'''),
    (TRANSPORT, 'plane selection', '''  switch (_pci_did) {
  case kPciDidRtl8852ce:
''', '''  switch (_pci_did) {
#if defined(DEVOURER_HAVE_JAGUAR1)
  case 0x8812: /* RTL8812AE */
    _dma = std::make_unique<PcieDma8812a>(*this, _logger, _cfg.rx_poll_us);
    return true;
#endif
  case kPciDidRtl8852ce:
'''),

    (DRIVER, 'PCIe factory', '''  /* Chip identity from SYS_CFG2 (0x00FC) over BAR2 MMIO''', '''#if defined(DEVOURER_HAVE_JAGUAR1)
  /* By PCI id, which already chose this card's DMA plane. */
  if (transport->pci_vendor_id() == 0x10ec &&
      transport->pci_device_id() == 0x8812) {
    _logger->info("Creating RtlJaguarDevice for RTL8812AE over PCIe (chip-id "
                  "0x{:02x})",
                  transport->mmio_read<uint8_t>(0x00FC));
    /* A driver's card-disable locks the power and clock registers; reading the
     * EFUSE needs them. */
    transport->mmio_write<uint8_t>(0x001C, 0);
    return std::make_unique<RtlJaguarDevice>(
        RtlAdapter(std::move(transport), _logger, cfg), _logger, cfg);
  }
#endif

  /* Chip identity from SYS_CFG2 (0x00FC) over BAR2 MMIO'''),

    (HAL_H, 'bring-up declarations', '''  bool InitLLTTable8812A(uint8_t txpktbuf_bndy);
''', '''  bool InitLLTTable8812A(uint8_t txpktbuf_bndy);
  /* RTL8812AE (PCIe) only. */
  void _ResetMac_8812AE();
  bool _InitMac_8812AE();
'''),
    (HAL, 'bring-up functions', '''bool HalModule::InitLLTTable8812A(uint8_t txpktbuf_bndy) {
''', '''/* RTL8812AE, before power-on: whatever the previous driver left running is
 * stopped. Linux rtl8821ae_hw_init up to _rtl8821ae_init_mac. */
void HalModule::_ResetMac_8812AE() {
  using namespace std::chrono_literals;
  const uint8_t cr = _device.rtw_read8(REG_CR);
  bool running = cr != 0 && cr != 0xEA;

  /* The debug port shows a hung PCIe DMA engine: [1] RX, [0] TX. */
  if (!(_device.rtw_read8(REG_DBI_CTRL + 3) & BIT2)) {
    _device.rtw_write8(REG_DBI_CTRL + 3,
                       (uint8_t)(_device.rtw_read8(REG_DBI_CTRL + 3) | BIT2));
    std::this_thread::sleep_for(100ms);
  }
  const uint8_t hang = _device.rtw_read8(REG_DBI_CTRL + 3);
  _logger->info("RTL8812AE: REG_CR=0x{:02x} DMA debug=0x{:02x}", unsigned(cr),
                unsigned(hang));
  if (hang & (BIT0 | BIT1)) {
    _logger->warn("RTL8812AE: PCIe DMA hang, resetting the engine");
    _device.rtw_write8(REG_RSV_CTRL,
                       (uint8_t)(_device.rtw_read8(REG_RSV_CTRL) & ~BIT1));
    _device.rtw_write8(REG_RXPKT_NUM + 2,
                       (uint8_t)(_device.rtw_read8(REG_RXPKT_NUM + 2) | BIT2));
    _device.rtw_write8(REG_PCIE_CTRL_REG + 1, 0xFF);
    if (running)
      _device.rtw_write8(REG_CR, 0);
    const uint8_t fen = _device.rtw_read8(REG_SYS_FUNC_EN + 1);
    _device.rtw_write8(REG_SYS_FUNC_EN + 1, (uint8_t)(fen & ~BIT0));
    _device.rtw_write8(REG_SYS_FUNC_EN + 1, (uint8_t)(fen | BIT0));
    if (running)
      _device.rtw_write8(REG_CR, 0xFF);
    running = false;
  }
  if (running)
    PowerOff();

  _device.rtw_write8(REG_RSV_CTRL, 0);
  _device.rtw_write8(REG_APS_FSMCO + 1,
                     (uint8_t)(_device.rtw_read8(REG_APS_FSMCO + 1) & ~BIT7));
}

/* RTL8812AE, after power-on and before the firmware: packet-buffer layout,
 * queue map and rings. Linux _rtl8821ae_init_mac + _rtl8821ae_llt_table_init. */
bool HalModule::_InitMac_8812AE() {
  constexpr uint8_t kBoundary = 0xF7;
  _device.rtw_write8(REG_APS_FSMCO,
                     (uint8_t)(_device.rtw_read8(REG_APS_FSMCO) | BIT4));
  _device.rtw_write8(REG_GPIO_MUXCFG + 1,
                     (uint8_t)(_device.rtw_read8(REG_GPIO_MUXCFG + 1) & ~BIT4));

  _device.rtw_write8(REG_TRXFF_BNDY, kBoundary);
  _device.rtw_write16(REG_TRXFF_BNDY + 2, MAX_RX_DMA_BUFFER_SIZE_8812 - 1);
  _device.rtw_write8(REG_TDECTRL + 1, kBoundary);
  _device.rtw_write8(REG_BCNQ_BDNY, kBoundary);
  _device.rtw_write8(REG_MGQ_BDNY, kBoundary);
  _device.rtw_write8(REG_PBP, 0x31);
  if (!InitLLTTable8812A(kBoundary))
    return false;
  /* 8 pages each for the high and low queues, 230 shared, none for normal. */
  _device.rtw_write32(REG_RQPN, 0x80e60808);
  _device.rtw_write8(REG_RQPN_NPQ, 0);

  _device.rtw_write16(
      REG_TRXDMA_CTRL,
      (uint16_t)((_device.rtw_read16(REG_TRXDMA_CTRL) & 0xF) | 0xF5B1));
  _device.hci_setup();
  _device.rtw_write8(0x0577, 0x03); /* REG_SECONDARY_CCA_CTRL */
  _device.rtw_write8(REG_SYS_CFG, (uint8_t)(_device.rtw_read8(REG_SYS_CFG) & 0x7F));
  return true;
}

bool HalModule::InitLLTTable8812A(uint8_t txpktbuf_bndy) {
'''),
    (HAL, 'reset instead of the USB RF pokes', '''  if (!is_8814a) {
    if (!is_8821) {
      _device.rtw_write8(REG_RF_CTRL, 5);
''', '''  const bool pcie = !_device.is_usb(); /* RTL8812AE */
  if (!is_8814a) {
    if (pcie) {
      _ResetMac_8812AE();
    } else if (!is_8821) {
      _device.rtw_write8(REG_RF_CTRL, 5);
'''),
    (HAL, 'no USB reset on PCIe', '''    _device.rtl8812au_hw_reset();

    auto initPowerOnStatus''', '''    if (!pcie)
      _device.rtl8812au_hw_reset();

    auto initPowerOnStatus'''),
    (HAL, 'packet buffer setup', '''    if (!InitLLTTable8812A(txpktbuf_bndy)) {
''', '''    if (!(pcie ? _InitMac_8812AE() : InitLLTTable8812A(txpktbuf_bndy))) {
'''),
    (HAL, 'no bulk-OUT check on PCIe', '''  _InitHardwareDropIncorrectBulkOut_8812A();
  timer.stage("llt");''', '''  if (!pcie)
    _InitHardwareDropIncorrectBulkOut_8812A();
  timer.stage("llt");'''),
    (HAL, 'queues set up once', '''  } else {
    if (is_8821) {
      _InitQueueReservedPage_8821AUsb();
''', '''  } else if (!pcie) { /* _InitMac_8812AE did this, before the firmware */
    if (is_8821) {
      _InitQueueReservedPage_8821AUsb();
'''),
    (HAL, 'no USB tail on PCIe', '''  /* Reset USB mode switch setting */
  _device.rtw_write8(REG_SDIO_CTRL_8812, 0x0);
  _device.rtw_write8(REG_ACLK_MON, 0x0);
''', '''  /* Reset USB mode switch setting */
  if (!pcie) {
    _device.rtw_write8(REG_SDIO_CTRL_8812, 0x0);
    _device.rtw_write8(REG_ACLK_MON, 0x0);
  }
'''),
    (HAL, 'no USB power mode on PCIe', '''  if (!is_8814a) {
    _device.rtw_write8(REG_USB_HRPWM, 0);
  }
''', '''  if (!is_8814a && !pcie) {
    _device.rtw_write8(REG_USB_HRPWM, 0);
  }
  /* Linux rtl8821ae_hw_init, for boards with these front ends. */
  if (pcie && (_eepromManager->rfe_type == 1 || _eepromManager->rfe_type == 5))
    _device.phy_set_bb_reg(0x900, 0x00000303, 0x0302);
  /* When the MAC answers a frame (ACK, CTS, block ack). The MAC table leaves
   * 0x0e; Linux and the vendor driver both set 0x0a once they join a network,
   * which monitor mode never does. A late ACK makes the sender repeat. */
  if (pcie)
    _device.rtw_write8(REG_RESP_SIFS_OFDM + 1, 0x0a);
'''),
    (HAL, 'pause DMA before teardown', '''  /* Halt the MAC engines before pulling power out from under them, so the
''', '''  if (!_device.is_usb())
    _device.rtw_write8(REG_PCIE_CTRL_REG + 1, 0xFF); /* pause TX/RX DMA */
  /* Halt the MAC engines before pulling power out from under them, so the
'''),
    (HAL, 'MCU stopped before power-off', '''  const bool ok = HalPwrSeqCmdParsing(disable_flow);
''', '''  if (!_device.is_usb()) { /* Linux _rtl8821ae_poweroff_adapter */
    _device.rtw_write8(REG_SYS_FUNC_EN + 1,
                       (uint8_t)(_device.rtw_read8(REG_SYS_FUNC_EN + 1) & ~BIT2));
    _device.rtw_write8(REG_MCUFWDL, 0);
  }
  const bool ok = HalPwrSeqCmdParsing(disable_flow);
'''),
    (HAL, 'PCI power sequence', '''    const uint8_t kIntfBit = PWR_INTF_USB_MSK;
''', '''    const uint8_t kIntfBit =
        _device.is_usb() ? PWR_INTF_USB_MSK : PWR_INTF_PCI_MSK;
'''),
    (HAL, 'PHY tables see the bus (platform)', '''                     ((uint32_t)RTL871X_HCI_TYPE_RTW_USB & 0xF0) << 16 |
''', '''                     (hci_type & 0xF0) << 16 |
'''),
    (HAL, 'PHY tables see the bus (interface)', '''                     ((uint32_t)RTL871X_HCI_TYPE_RTW_USB & 0x0F) << 8 | boardType;
''', '''                     (hci_type & 0x0F) << 8 | boardType;
'''),
    (HAL, 'PHY tables see the bus (value)', '''  uint32_t pkg_type_for_para = 15;
''', '''  uint32_t pkg_type_for_para = 15;
  const uint32_t hci_type = _device.is_usb() ? RTL871X_HCI_TYPE_RTW_USB : BIT0;
'''),
    (HAL, 'no USB aggregation on PCIe', '''void HalModule::init_UsbAggregationSetting_8812A() {
''', '''void HalModule::init_UsbAggregationSetting_8812A() {
  if (!_device.is_usb())
    return;
'''),
    (HAL, 'no USB RX burst on PCIe', '''  _device.rtw_write8(0xf050, 0x01); /* usb3 rx interval */
  _device.rtw_write16(
      REG_RXDMA_STATUS,
      0x7400); /* burset lenght=4, set 0x3400 for burset length=2 */
  _device.rtw_write8(0x289, 0xf5); /* for rxdma control */
''', '''  if (_device.is_usb()) {
    _device.rtw_write8(0xf050, 0x01); /* usb3 rx interval */
    _device.rtw_write16(
        REG_RXDMA_STATUS,
        0x7400); /* burset lenght=4, set 0x3400 for burset length=2 */
    _device.rtw_write8(0x289, 0xf5); /* for rxdma control */
  }
'''),
    (HAL, 'no USB speed on PCIe', '''    speedvalue = BIT7;
  }

  if ((speedvalue & BIT7) != 0) {
''', '''    speedvalue = BIT7;
  }

  if (!_device.is_usb()) {
    /* no USB burst size to choose */
  } else if ((speedvalue & BIT7) != 0) {
'''),
    (HAL, 'baseband enabled from PCIe', '''  TmpU1B |= FEN_USBA;
''', '''  TmpU1B |= _device.is_usb() ? FEN_USBA : FEN_PCIEA;
'''),

    (EEPROM, 'no USB strap on PCIe', '''  if (version_id.ICType != CHIP_8814A) {
    hal_ReadUsbType_8812AU();
''', '''  if (version_id.ICType != CHIP_8814A && _device.is_usb()) {
    hal_ReadUsbType_8812AU();
'''),
    (EEPROM, 'MAC address offset', '''    default:         off = 0xD7; break; /* 8812AU / 8811AU (8812 silicon) */
''', '''    default: /* 8812AE, else 8812AU / 8811AU (8812 silicon) */
      off = _device.is_usb() ? 0xD7 : 0xD0;
      break;
'''),
    (EEPROM, 'PHY table context', '''      .support_interface = kOdmItrfUsb,
''', '''      .support_interface = _device.is_usb() ? kOdmItrfUsb : uint8_t{0x01},
'''),
    (EEPROM, 'RFE fallback', '''void EepromManager::Hal_ReadRFEType_8812A() {
''', '''void EepromManager::Hal_ReadRFEType_8812A() {
  if (!_device.is_usb()) { /* Linux _rtl8821ae_read_rfe_type, for RTL8812AE */
    const uint8_t option = efuse_eeprom_data[EEPROM_RFE_OPTION_8812];
    const bool amp_2g = ExternalPA_2G || ExternalLNA_2G;
    if (_device.AutoloadFailFlag)
      rfe_type = 4;
    else if (!(option & BIT7)) {
      rfe_type = option & 0x3F;
      if (rfe_type == 4 && (amp_2g || external_pa_5g || external_lna_5g))
        rfe_type = 2;
    } else if (!external_lna_5g)
      rfe_type = 4;
    else if (!external_pa_5g)
      rfe_type = 2;
    else
      rfe_type = ExternalPA_2G && ExternalLNA_2G ? 3 : 0;
    _logger->info("RFE Type: 0x{:X} (EFUSE 0x{:02X})", rfe_type,
                  unsigned(option));
    return;
  }
'''),

    # sleep_for(1us) lasts a whole 15 ms tick on Windows, and the BB and RF
    # tables wait that long after every entry: 12 s of bring-up, measured.
    (HAL, 'delay include', '''#include "PhyTableLoader.h"
''', '''#include "PhyTableLoader.h"
#include "PreciseDelay.h"
'''),
    (HAL, 'table delays', '''  std::this_thread::sleep_for(std::chrono::microseconds(us));
''', '''  devourer::precise_delay_us(us);
'''),

    (FIRMWARE, '32-bit firmware writes', '''  blockSize_p1 = MAX_REG_BOLCK_SIZE;

''', '''  if (!_device.is_usb()) { /* this bus takes the image in 32-bit writes */
    int at = 0;
    for (; at + 4 <= buffSize; at += 4) {
      uint32_t word;
      std::memcpy(&word, buffer + at, 4);
      _device.rtw_write32((uint16_t)(FW_START_ADDRESS + at), word);
    }
    for (; at < buffSize; at++)
      _device.rtw_write8((uint16_t)(FW_START_ADDRESS + at), buffer[at]);
    return true;
  }

  blockSize_p1 = MAX_REG_BOLCK_SIZE;

'''),

    # The radio asks for 80 MHz without saying which 20 MHz slice is primary,
    # so the card was not told where its ACKs and narrower frames belong.
    (BW, 'slice include', '''#include "InitTimer.h"
#include "registry_priv.h"
''', '''#include "InitTimer.h"
#include "PcieDma8812aDesc.h"
#include "registry_priv.h"
'''),
    (BW, 'primary slice', '''  center_ch = rtw_get_center_ch(channel, bwmode, channel_offset);
  if (bwmode == ChannelWidth_t::CHANNEL_WIDTH_80) {
''', '''  center_ch = rtw_get_center_ch(channel, bwmode, channel_offset);
  if (!_device.is_usb() && bwmode == ChannelWidth_t::CHANNEL_WIDTH_80)
    channel_offset = devourer::pcie_8812a::primary_in_40(channel);
  if (bwmode == ChannelWidth_t::CHANNEL_WIDTH_80) {
'''),
    (DEVICE, 'slice include', '''#include "NoiseFloorMath.h" /* active''', '''#include "PcieDma8812aDesc.h"
#include "NoiseFloorMath.h" /* active'''),
    (DEVICE, 'slice of a sent frame', '''  SET_TX_DESC_DATA_BW_8812(usb_frame, BWSettingOfDesc);
''', '''  SET_TX_DESC_DATA_BW_8812(usb_frame, BWSettingOfDesc);
  if (!_device.is_usb() && _channel.ChannelWidth == CHANNEL_WIDTH_80 &&
      BWSettingOfDesc != 2) /* Linux rtl8821ae_sc_mapping */
    SET_TX_DESC_DATA_SC_8812(usb_frame, devourer::pcie_8812a::data_sc_in_80(
                                            _channel.Channel,
                                            BWSettingOfDesc == 1));
'''),

    # A phone moves between two channels of the block during a transfer.
    (BW, 'another slice of the same block', '''  if (_currentChannelBw != ChannelWidth_t::CHANNEL_WIDTH_20) {
    /* Wider-bandwidth hop.''', '''  /* The same 80 MHz block: only which slice is primary changes. */
  if (!_device.is_usb() &&
      _currentChannelBw == ChannelWidth_t::CHANNEL_WIDTH_80 &&
      rtw_get_center_ch(channel, _currentChannelBw, 0) == _currentChannel) {
    _cur40MhzPrimeSc = devourer::pcie_8812a::primary_in_40(channel);
    _cur80MhzPrimeSc = channel < _currentChannel ? HAL_PRIME_CHNL_OFFSET_LOWER
                                                 : HAL_PRIME_CHNL_OFFSET_UPPER;
    const uint8_t sc = phy_GetSecondaryChnl_8812();
    _device.rtw_write8(REG_DATA_SC_8812, sc);
    _device.phy_set_bb_reg(rRFMOD_Jaguar, 0x3C, sc);
    _last_subchnl = sc;
    return true;
  }

  if (_currentChannelBw != ChannelWidth_t::CHANNEL_WIDTH_20) {
    /* Wider-bandwidth hop.'''),
    (RADIO, 'slots include', '''#include "RadiotapBuilder.h"
''', '''#include "PeerSlots.h"
#include "PreciseDelay.h"
#include "RadiotapBuilder.h"
'''),
    (RADIO, 'slots of the session', '''  std::atomic<uint64_t> for_us{0};
''', '''  bool follow_turns = false; /* nekodrop (RTL8812AE) */
  devourer::pcie_8812a::PeerSlots turns;
  std::atomic<uint64_t> for_us{0};
'''),
    (RADIO, 'slots of the sender', '''  note_station(frame, session);
  if (frame.size() < kMacHeaderBytes) return;
''', '''  note_station(frame, session);
  if (frame.size() < kMacHeaderBytes) return;
  if (session.follow_turns) { /* nekodrop (RTL8812AE) */
    if ((frame[0] & kFrameTypeMask) == kFrameTypeData &&
        session.own.equals(frame.data() + kReceiverOffset))
      session.turns.sends_to_us(frame.data() + kSenderOffset);
    session.turns.heard(body, micros(RateLadder::Clock::now()));
  }
'''),
    (RADIO, 'follower start', '''  std::thread receiver([&] {
''', '''  /* nekodrop (RTL8812AE): answer the phone on the channel it is on. */
  const auto caps = radio->GetAdapterCaps();
  session.follow_turns =
      options->usb_id.empty() && options->width_mhz == 80 &&
      caps.generation == devourer::ChipGeneration::Jaguar1;
  uint64_t turns = 0;
  std::thread follower;
  if (session.follow_turns)
    follower = std::thread([&] {
      uint8_t on = channel;
      while (!stopping()) {
        const uint8_t now =
            session.turns.channel(micros(RateLadder::Clock::now()), channel);
        if (now != on) {
          radio->FastRetune(now);
          on = now;
          turns++;
        }
        devourer::precise_delay_us(1000);
      }
    });
  std::thread receiver([&] {
'''),
    (RADIO, 'follower stop', '''  g_devourer_should_stop = true;
  radio->StopRxLoop();
''', '''  g_devourer_should_stop = true;
  if (follower.joinable()) { /* nekodrop (RTL8812AE): before the card stops */
    follower.join();
    logger->info("radio: changed channel with the phone {} times", turns);
  }
  radio->StopRxLoop();
'''),
]


def read(path):
    with open(path, encoding='utf-8', newline='') as f:
        text = f.read()
    return text.replace('\r\n', '\n'), '\r\n' if '\r\n' in text else '\n'


# Check every place first, so a mismatch leaves the sources as they were.
files, changed = {}, 0
for path, label, old, new in EDITS:
    text, eol = files.get(path) or read(path)
    if new not in text:
        if text.count(old) != 1:
            sys.exit(f'{path.name}: {label} anchor not found exactly once; '
                     f'update patch-radio-8812ae.py')
        text = text.replace(old, new, 1)
        changed += 1
    files[path] = text, eol

for path, (text, eol) in files.items():
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(text.replace('\n', eol))
for source in new_files.iterdir():
    target = root / 'radio' / 'tests' if source.stem.endswith('_test') else dev / 'src'
    shutil.copyfile(source, target / source.name)

print(f'devourer: RTL8812AE (10EC:8812) PCIe port applied ({changed} edits)'
      if changed else 'devourer: RTL8812AE PCIe port already present')
