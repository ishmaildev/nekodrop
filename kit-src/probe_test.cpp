// SPDX-License-Identifier: GPL-2.0-only
/* Bench check of transmit: listens, then broadcasts wildcard probe requests and
 * counts the probe responses addressed to this card.
 * Usage: probe_test <channel>. Exit 0 = answered, 3 = no answer, 1 = failed. */

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

#include "PcieTransport.h"
#include <libusb.h>
#include "DeviceSession.h"
#include "RadiotapBuilder.h"
#include "RxPacket.h"
#include "SelectedChannel.h"
#include "SignalStop.h"
#include "WiFiDriver.h"
#include "logger.h"

namespace {
using Mac = std::array<uint8_t, 6>;
constexpr int kProbes = 40; /* more than the card's 32-slot ring */
constexpr uint8_t kProbeResponse = 0x50;
constexpr uint8_t kBeacon = 0x80;

std::vector<uint8_t> probe_request(const Mac &own, int sequence) {
  std::vector<uint8_t> f =
      devourer::build_stream_radiotap(devourer::parse_tx_mode_str("6M"));
  const uint8_t head[] = {0x40, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
  f.insert(f.end(), std::begin(head), std::end(head));
  f.insert(f.end(), own.begin(), own.end());
  f.insert(f.end(), 6, 0xff);
  f.push_back(static_cast<uint8_t>(sequence << 4));
  f.push_back(static_cast<uint8_t>(sequence >> 4));
  /* any network; 6, 9, 12, 18, 24, 36, 48, 54 Mbit/s */
  const uint8_t body[] = {0, 0, 1, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c};
  f.insert(f.end(), std::begin(body), std::end(body));
  return f;
}
} /* namespace */

int main(int argc, char **argv) {
  const int channel = argc > 1 ? std::atoi(argv[1]) : 0;
  /* Channels where any station may transmit first: no radar or passive ones. */
  if (channel != 1 && channel != 6 && channel != 11 && channel != 44 &&
      channel != 149) {
    std::fprintf(stderr, "usage: %s 1|6|11|44|149\n", argv[0]);
    return 2;
  }
  using namespace std::chrono_literals;
  auto logger = std::make_shared<Logger>();
  install_devourer_signal_handlers();

  WiFiDriver driver(logger);
  devourer::DeviceSession session{logger};
  auto transport = devourer::PcieTransport::Open("win", logger);
  if (!transport) return 1;
  auto owner = driver.CreateRadioPcie(std::move(transport), devourer::DeviceConfig{});
  if (!owner) return 1;
  session.adopt_device(std::move(owner));
  IRadio *radio = session.device();

  std::atomic<bool> sending{false};
  std::atomic<unsigned> heard{0}, before{0}, answers{0};
  std::mutex lock;
  std::set<Mac> responders;
  std::map<Mac, std::pair<unsigned, int>> networks; /* beacons, best level */
  Mac own{};
  try {
    radio->InitWrite(SelectedChannel{.Channel = static_cast<uint8_t>(channel),
                                     .ChannelOffset = 0,
                                     .ChannelWidth = CHANNEL_WIDTH_20,
                                     .Band = 0});
  } catch (const std::exception &error) {
    logger->error("bring-up failed: {}", error.what());
    return 1;
  }
  if (!radio->GetPermanentMacAddress(own.data()) || (own[0] & 1)) {
    logger->error("the card's own address could not be read");
    radio->Stop();
    return 1;
  }
  std::thread receiver([&] {
    radio->StartRxLoop([&](const Packet &p) {
      heard++;
      if (p.RxAtrib.crc_err || p.Data.size() < 24) return;
      if (p.Data[0] == kBeacon) {
        Mac from;
        std::memcpy(from.data(), p.Data.data() + 10, from.size());
        const std::lock_guard<std::mutex> guard(lock);
        auto &seen = networks[from];
        seen.first++;
        seen.second = (std::max)(seen.second, p.RxAtrib.rssi[0] & 0x7F);
      }
      if (p.Data[0] != kProbeResponse ||
          std::memcmp(p.Data.data() + 4, own.data(), own.size()) != 0)
        return;
      if (!sending) {
        before++;
        return;
      }
      answers++;
      Mac from;
      std::memcpy(from.data(), p.Data.data() + 10, from.size());
      const std::lock_guard<std::mutex> guard(lock);
      responders.insert(from);
    });
  });

  std::this_thread::sleep_for(2s); /* control: nobody should answer yet */
  sending = true;
  int accepted = 0;
  for (int i = 0; i < kProbes && !g_devourer_should_stop; i++) {
    const auto frame = probe_request(own, i);
    accepted += radio->send_packet(frame.data(), frame.size()) ? 1 : 0;
    std::this_thread::sleep_for(100ms);
  }
  std::this_thread::sleep_for(500ms);

  g_devourer_should_stop = true;
  radio->StopRxLoop();
  receiver.join();
  radio->Stop();
  std::printf("\nchannel %d: %u frames heard; %d of %d probes accepted; replies to us: "
              "%u before sending, %u after, from %zu device(s)\n",
              channel, heard.load(), accepted, kProbes, before.load(), answers.load(),
              responders.size());
  /* Levels only, no names or addresses: is anyone near enough to answer? */
  std::printf("networks beaconing here: %zu\n", networks.size());
  for (const auto &[mac, seen] : networks)
    std::printf("  level %d dBm or so, %u beacons%s\n", seen.second - 110, seen.first,
                responders.count(mac) ? ", answered" : "");
  return answers ? 0 : 3;
}
