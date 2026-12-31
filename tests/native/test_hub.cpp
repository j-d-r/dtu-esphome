// Native test of the DTU hubs: the real scheduler, retries and record handling of dtu_base.cpp,
// dtu_cmt.cpp and dtu_rf24.cpp, run against simulated inverters and a simulated clock.
//
// The ESPHome classes are the stand-ins in stubs/. The two radio drivers are replaced at link time:
// this file defines the Cmt2300a and Nrf24l01 methods the hubs call, so cmt2300a.cpp and
// nrf24l01.cpp are not linked and register-level behaviour is not covered here. Run via
// `pytest tests/unit/test_native_hub.py`; pass -v to the binary to see the hubs' log.

#include "esphome/components/hoymiles_dtu_cmt/dtu_cmt.h"
#include "esphome/components/hoymiles_dtu_rf24/dtu_rf24.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/time.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

using namespace esphome;
using namespace esphome::hoymiles_dtu;

using Bytes = std::vector<uint8_t>;

static int g_failures = 0;
static const char *g_test = "";
static bool g_verbose = false;
static std::vector<std::string> g_log;

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s (%s:%d): %s\n", g_test, __FILE__, __LINE__, #cond); \
      g_failures++; \
    } \
  } while (0)

#define CHECK_NEAR(actual, expected) CHECK(std::fabs((actual) - (expected)) < 0.001f)

#define CHECK_EQ(actual, expected) \
  do { \
    const long long a_ = static_cast<long long>(actual); \
    const long long e_ = static_cast<long long>(expected); \
    if (a_ != e_) { \
      std::printf("FAIL %s (%s:%d): %s is %lld, expected %lld\n", g_test, __FILE__, __LINE__, #actual, a_, e_); \
      g_failures++; \
    } \
  } while (0)

// --- Simulated clock ----------------------------------------------------------------------------

static constexpr std::time_t EPOCH = 1800000000;

static uint32_t g_now_ms = 0;
static bool g_clock_set = true;

// Replaces the C library's time(): like an ESP's, it counts up from 1970 until it is set.
extern "C" std::time_t time(std::time_t *out) noexcept {
  const std::time_t now = (g_clock_set ? EPOCH : 0) + g_now_ms / 1000;
  if (out != nullptr) {
    *out = now;
  }
  return now;
}

namespace esphome {
uint32_t millis() { return g_now_ms; }

void get_mac_address_raw(uint8_t *mac) {
  const uint8_t fake[6] = {0x24, 0x6F, 0x28, 0x01, 0x02, 0x03};
  memcpy(mac, fake, sizeof(fake));
}

void test_log(char level, const char *format, ...) {
  char line[512];
  va_list args;
  va_start(args, format);
  std::vsnprintf(line, sizeof(line), format, args);
  va_end(args);
  g_log.emplace_back(line);
  if (g_verbose) {
    std::printf("%8u %c %s\n", g_now_ms, level, line);
  }
}
}  // namespace esphome

// --- Simulated inverters ------------------------------------------------------------------------

static constexpr uint32_t DTU_SERIAL = 0x88010203;  // from the MAC above
static constexpr uint8_t BOOT_CHANNEL = 32;         // EU, 868 MHz
static constexpr uint8_t WORK_CHANNEL = 20;         // EU, 865 MHz

static constexpr uint8_t OP_RF_INFO = 0x06;
static constexpr uint8_t OP_TELEMETRY = 0x15;
static constexpr uint8_t OP_POWER_LIMIT = 0x51;
static constexpr uint8_t OP_CHANNEL_CHANGE = 0x56;

static void put32(uint8_t *out, uint32_t value) {
  for (int i = 0; i < 4; i++) {
    out[i] = value >> (24 - 8 * i);
  }
}

static uint32_t get32(const uint8_t *in) {
  return (uint32_t(in[0]) << 24) | (uint32_t(in[1]) << 16) | (uint32_t(in[2]) << 8) | in[3];
}

static Bytes make_packet(uint8_t opcode, uint64_t serial, uint8_t index, const Bytes &data, uint32_t dtu = DTU_SERIAL) {
  Bytes packet(10);
  packet[0] = opcode;
  put32(&packet[1], static_cast<uint32_t>(serial));
  put32(&packet[5], dtu);
  packet[9] = index;
  packet.insert(packet.end(), data.begin(), data.end());
  packet.push_back(hm_crc8(packet.data(), packet.size()));
  return packet;
}

// The reply packets for a record: CRC16 appended, split into 16-byte fragments.
static std::vector<Bytes> make_fragments(uint64_t serial, Bytes record) {
  const uint16_t crc = hm_crc16(record.data(), record.size());
  record.push_back(crc >> 8);
  record.push_back(crc & 0xFF);
  std::vector<Bytes> fragments;
  const size_t count = (record.size() + 15) / 16;
  for (size_t i = 0; i < count; i++) {
    const auto begin = record.begin() + i * 16;
    const auto end = i + 1 < count ? begin + 16 : record.end();
    const uint8_t index = (i + 1) | (i + 1 == count ? 0x80 : 0);
    fragments.push_back(make_packet(0x95, serial, index, Bytes(begin, end)));
  }
  return fragments;
}

// A 2-input HMS record (42 bytes, three fragments) with only the AC values filled in.
static Bytes hms_record(uint16_t power_dw = 3300) {
  Bytes record(42);
  record[26] = 2310 >> 8;
  record[27] = 2310 & 0xFF;
  record[30] = power_dw >> 8;
  record[31] = power_dw & 0xFF;
  return record;
}

struct FakeInverter {
  explicit FakeInverter(uint64_t serial) : serial(serial), fragments(make_fragments(serial, hms_record())) {}

  uint64_t serial;
  std::vector<Bytes> fragments;
  // Overrides `fragments`: the reply to the n-th telemetry request (from 1).
  std::function<std::vector<Bytes>(int n)> telemetry;
  bool powered{true};
  uint8_t channel{BOOT_CHANNEL};  // CMT2300A frequency channel it listens on
  uint8_t limit_status{0};        // status byte of its power-limit confirmation, 0 = accepted
  bool confirms_limits{true};
  int telemetry_requests{0};
  int limit_requests{0};
  // Replies to the device info requests, by data type; without one the inverter stays silent.
  std::map<uint8_t, std::vector<Bytes>> dev_info;
  std::vector<uint8_t> dev_info_requests;  // the data types asked for

  std::vector<Bytes> rf_info;  // the reply to the radio module request
  int rf_info_requests{0};

  std::vector<Bytes> receive(const Bytes &packet) {
    if (packet[0] == OP_RF_INFO) {
      rf_info_requests++;
      return rf_info;
    }
    if (packet[0] == OP_CHANNEL_CHANGE) {
      channel = packet[12];
      return {};
    }
    if (packet[0] == OP_POWER_LIMIT) {
      limit_requests++;
      if (!confirms_limits) {
        return {};
      }
      return {make_packet(0xD1, serial, 0x81, {0, 0, 0x0B, limit_status})};
    }
    if (packet[10] != HM_REAL_TIME_RUN_DATA_DEBUG) {
      dev_info_requests.push_back(packet[10]);
      return dev_info[packet[10]];
    }
    telemetry_requests++;
    return telemetry ? telemetry(telemetry_requests) : fragments;
  }
};

struct Transmission {
  uint32_t at;
  uint8_t channel;
  Bytes data;
};

struct Reply {
  uint32_t at;
  uint8_t channel;
  Bytes data;
};

// What both fake radios share: who is out there, what was sent, and which replies are on their way.
struct Air {
  std::vector<FakeInverter *> inverters;
  std::vector<Transmission> sent;
  std::deque<Reply> replies;
  std::function<bool(const Transmission &)> lose;      // true: nobody hears this transmission
  std::function<bool(const Transmission &)> tx_stuck;  // true: the CMT2300A never reports TX done
  uint8_t channel{0};
  bool listening{false};
  // CMT2300A: replies come on the request's frequency. HM inverters hop channels while they reply,
  // in a pattern no reference pins down, so nRF24 replies are heard on any channel; the hub's own RX
  // schedule is checked through rx_channels instead.
  bool one_frequency{false};
  std::vector<std::pair<uint32_t, uint8_t>> rx_channels;  // nRF24: when the receiver moved to which channel
  bool heard{false};                                      // the last transmission reached its inverter (nRF24 auto-ACK)

  // `one_frequency`: only an inverter on the radio's channel hears it (CMT2300A).
  void transmit(const uint8_t *payload, uint8_t len, uint32_t airtime_ms, bool single_frequency) {
    CHECK(!listening);
    one_frequency = single_frequency;
    sent.push_back({g_now_ms, channel, Bytes(payload, payload + len)});
    heard = false;
    const Transmission &tx = sent.back();
    if (lose && lose(tx)) {
      return;
    }
    for (FakeInverter *inverter : inverters) {
      if (!inverter->powered || static_cast<uint32_t>(inverter->serial) != get32(&tx.data[1]) ||
          (one_frequency && inverter->channel != channel)) {
        continue;
      }
      heard = true;
      uint32_t at = g_now_ms + airtime_ms;
      for (const Bytes &packet : inverter->receive(tx.data)) {
        at += 30;
        replies.push_back({at, channel, packet});
      }
    }
  }

  // Replies that arrived while the radio was not listening are lost.
  void start_listening() {
    while (!replies.empty() && replies.front().at < g_now_ms) {
      replies.pop_front();
    }
    listening = true;
  }

  // A CMT reply that arrives while the radio listens on another frequency is lost.
  bool packet_available() {
    while (one_frequency && listening && !replies.empty() && replies.front().at <= g_now_ms &&
           replies.front().channel != channel) {
      replies.pop_front();
    }
    return listening && !replies.empty() && replies.front().at <= g_now_ms;
  }

  uint8_t read_packet(uint8_t *buffer) {
    const Bytes packet = replies.front().data;
    replies.pop_front();
    memcpy(buffer, packet.data(), packet.size());
    return packet.size();
  }

  int count(uint8_t opcode) const {
    int n = 0;
    for (const Transmission &tx : sent) {
      n += tx.data[0] == opcode;
    }
    return n;
  }
};

static Air g_air;

// --- Fake radio drivers -------------------------------------------------------------------------

namespace esphome::hoymiles_dtu {

static constexpr uint32_t CMT_AIRTIME_MS = 30;

bool Cmt2300a::setup() { return true; }
uint8_t Cmt2300a::channel_from_frequency(HmCmtRegion region, uint32_t frequency_hz) {
  return (frequency_hz - base_frequency_hz(region)) / HM_CMT_CHANNEL_STEP_HZ;
}
void Cmt2300a::set_channel(uint8_t channel) { channel_ = g_air.channel = channel; }
bool Cmt2300a::start_listening() {
  g_air.start_listening();
  return true;
}
void Cmt2300a::sleep() { g_air.listening = false; }
bool Cmt2300a::begin_transmit(const uint8_t *payload, uint8_t len) {
  g_air.listening = false;  // the chip leaves RX by itself
  g_air.transmit(payload, len, CMT_AIRTIME_MS, true);
  return true;
}
uint8_t Cmt2300a::read_packet(uint8_t *buffer) { return g_air.read_packet(buffer); }
bool Cmt2300a::drop_bad_packet() { return false; }
uint8_t Cmt2300a::read_register(uint8_t addr) {
  if (addr == CMT_REG_INT_CLR1) {
    const Transmission &tx = g_air.sent.back();
    const bool stuck = g_air.tx_stuck && g_air.tx_stuck(tx);
    return !stuck && g_now_ms - tx.at >= CMT_AIRTIME_MS ? CMT_MASK_TX_DONE_FLG : 0;
  }
  if (addr == CMT_REG_INT_FLAG) {
    return g_air.packet_available() ? CMT_MASK_RX_OK : 0;
  }
  if (addr == CMT_REG_RSSI_DBM) {
    return 128 - 70;
  }
  return 0;
}

static constexpr uint32_t NRF_ACK_MS = 1;
static constexpr uint32_t NRF_MAX_RT_MS = 10;

bool Nrf24l01::setup() { return true; }
void Nrf24l01::set_channel(uint8_t channel) {
  channel_ = g_air.channel = channel;
  if (g_air.listening) {
    g_air.rx_channels.emplace_back(g_now_ms, channel);
  }
}
void Nrf24l01::set_tx_address(const uint8_t *) {}
void Nrf24l01::set_rx_address(const uint8_t *) {}
void Nrf24l01::start_listening(uint8_t channel) {
  g_air.start_listening();
  set_channel(channel);
}
void Nrf24l01::stop_listening() { g_air.listening = false; }
void Nrf24l01::begin_transmit(const uint8_t *payload, uint8_t len) { g_air.transmit(payload, len, NRF_ACK_MS, false); }
Nrf24l01::TxResult Nrf24l01::poll_transmit(uint8_t *status) {
  *status = 0;
  const uint32_t elapsed = g_now_ms - g_air.sent.back().at;
  if (g_air.heard && elapsed >= NRF_ACK_MS) {
    return TxResult::ACKED;
  }
  return elapsed >= NRF_MAX_RT_MS ? TxResult::MAX_RT : TxResult::PENDING;
}
void Nrf24l01::abort_transmit() {}
bool Nrf24l01::packet_available() { return g_air.packet_available(); }
uint8_t Nrf24l01::read_packet(uint8_t *payload) { return g_air.read_packet(payload); }

}  // namespace esphome::hoymiles_dtu

// --- Test bench ---------------------------------------------------------------------------------

struct Entities {
  sensor::Sensor ac_power;
  sensor::Sensor signal_strength;
  text_sensor::TextSensor status;
  text_sensor::TextSensor last_seen;
  binary_sensor::BinarySensor producing;
};

// One hub with its inverters, driven like ESPHome does: update() every interval, loop() while enabled.
template<typename Hub> struct Bench {
  explicit Bench(const HmModelLayout &layout, std::vector<FakeInverter *> fakes, uint32_t interval_ms = 15000)
      : inverters(fakes.size()), entities(fakes.size()) {
    g_now_ms = 0;
    g_clock_set = true;
    g_air = Air{};
    g_log.clear();
    g_air.inverters = fakes;
    hub.set_update_interval(interval_ms);
    hub.set_last_radio_error_text_sensor(&radio_error);
    for (size_t i = 0; i < fakes.size(); i++) {
      inverters[i].set_serial(fakes[i]->serial);
      inverters[i].set_model("test model", layout);
      inverters[i].set_ac_power_sensor(&entities[i].ac_power);
      inverters[i].set_signal_strength_sensor(&entities[i].signal_strength);
      inverters[i].set_status_text_sensor(&entities[i].status);
      inverters[i].set_last_seen_text_sensor(&entities[i].last_seen);
      inverters[i].set_producing_binary_sensor(&entities[i].producing);
      hub.add_inverter(&inverters[i]);
    }
    hub.setup();
  }

  void run(uint32_t duration_ms) {
    for (uint32_t i = 0; i < duration_ms; i++) {
      g_now_ms++;
      if (g_now_ms % hub.get_update_interval() == 0) {
        hub.update();
      }
      if (hub.test_loop_enabled()) {
        hub.loop();
      }
    }
  }
  // Up to the next update(), plus enough time for the exchanges it starts.
  void run_poll() { run(hub.get_update_interval() - g_now_ms % hub.get_update_interval() + 6000); }

  Hub hub;
  std::vector<HoymilesInverter> inverters;
  std::vector<Entities> entities;
  text_sensor::TextSensor radio_error;
};

using HmsBench = Bench<HoymilesDtuCmt>;
using HmBench = Bench<HoymilesDtuRf24>;

static constexpr uint64_t HMS_SERIAL = 0x114400000001;
static constexpr uint64_t HMS_SERIAL_2 = 0x114400000002;
static constexpr uint64_t HM_SERIAL = 0x116182806989;

using States = std::vector<std::string>;

// --- HMS: frequency handling --------------------------------------------------------------------

static void test_hms_poll_moves_offline_inverter() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();

  // The channel change goes out on the boot frequency, then the request on ours.
  CHECK_EQ(g_air.sent.size(), 2);
  CHECK_EQ(g_air.sent[0].data[0], OP_CHANNEL_CHANGE);
  CHECK_EQ(g_air.sent[0].channel, BOOT_CHANNEL);
  CHECK_EQ(g_air.sent[1].data[0], OP_TELEMETRY);
  CHECK_EQ(g_air.sent[1].channel, WORK_CHANNEL);
  CHECK(bench.entities[0].ac_power.states == std::vector<float>{330.0f});
  CHECK(bench.entities[0].status.states == States{"online"});
  CHECK(bench.entities[0].producing.states == std::vector<bool>{true});
  CHECK(bench.entities[0].signal_strength.states == std::vector<float>{-70.0f});
  CHECK(!g_air.listening);
  CHECK(!bench.hub.test_loop_enabled());

  // Once it is online, a poll is just the request.
  bench.run_poll();
  CHECK_EQ(g_air.sent.size(), 3);
  CHECK_EQ(g_air.sent[2].data[0], OP_TELEMETRY);
}

static void test_hms_lost_channel_change_is_repeated() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  g_air.lose = [](const Transmission &) { return g_air.sent.size() == 1; };
  bench.run_poll();
  CHECK_EQ(g_air.count(OP_CHANNEL_CHANGE), 2);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_hms_restarted_inverter_recovers_in_one_poll() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  fake.channel = BOOT_CHANNEL;  // a power cut we did not notice: its status is still online
  bench.run_poll();
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 2);
}

static void test_hms_power_limit_moves_offline_inverter() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.hub.set_power_limit(50, true);
  bench.run(5000);  // before the first poll
  CHECK_EQ(g_air.sent.size(), 2);
  CHECK_EQ(g_air.sent[0].data[0], OP_CHANNEL_CHANGE);
  CHECK_EQ(g_air.sent[0].channel, BOOT_CHANNEL);
  CHECK(g_air.sent[1].data[14] == 0x00 && g_air.sent[1].data[15] == 0x03);  // persistent, HMS encoding
  CHECK_EQ(fake.limit_requests, 1);
  CHECK(bench.radio_error.states == States{""});
}

static void test_hms_power_limit_repeats_lost_channel_change() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  g_air.lose = [](const Transmission &) { return g_air.sent.size() == 1; };
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(g_air.count(OP_CHANNEL_CHANGE), 2);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK(bench.radio_error.states == States{""});
}

static void test_hms_silent_inverter_gets_three_tries() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(g_air.count(OP_CHANNEL_CHANGE), 3);
  CHECK_EQ(g_air.count(OP_TELEMETRY), 3);
  CHECK(std::string(bench.inverters[0].get_last_error()) == "no response");
  CHECK(bench.entities[0].signal_strength.states.empty());
  CHECK(!g_air.listening);
}

static void test_hms_configured_frequency() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.hub.set_frequency(866000000);
  bench.hub.setup();
  bench.run_poll();
  CHECK_EQ(g_air.sent.size(), 2);
  if (g_air.sent.size() < 2) {
    return;
  }
  CHECK_EQ(g_air.sent[0].data[12], 24);  // (866 - 860) MHz / 250 kHz
  CHECK_EQ(g_air.sent[1].channel, 24);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_hms_stuck_channel_change_still_sends_the_request() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  g_air.tx_stuck = [](const Transmission &tx) { return tx.data[0] == OP_CHANNEL_CHANGE; };
  bench.run_poll();
  CHECK_EQ(g_air.sent.size(), 2);
  if (g_air.sent.size() < 2) {
    return;
  }
  CHECK_EQ(g_air.sent[1].data[0], OP_TELEMETRY);
  CHECK_EQ(g_air.sent[1].channel, WORK_CHANNEL);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_hms_stuck_request_is_a_tx_timeout() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  g_air.tx_stuck = [](const Transmission &tx) { return tx.data[0] == OP_TELEMETRY; };
  bench.run_poll();
  CHECK(std::string(bench.inverters[0].get_last_error()) == "tx timeout");
  CHECK(bench.entities[0].ac_power.states.empty());
  CHECK(!g_air.listening);
  CHECK(!bench.hub.test_loop_enabled());
}

// --- Power limit --------------------------------------------------------------------------------

static void test_radio_error_clears_on_accepted_limit() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake}, 60000);
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK(bench.radio_error.states == States{"no confirmation"});
  fake.powered = true;
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK((bench.radio_error.states == States{"no confirmation", ""}));
}

static void test_rejected_limit_is_not_retried() {
  FakeInverter fake(HMS_SERIAL);
  fake.limit_status = 1;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake}, 60000);
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK(bench.radio_error.states == States{"power-limit rejected"});
}

static int count_log(const char *text) {
  int n = 0;
  for (const std::string &line : g_log) {
    n += line.find(text) != std::string::npos;
  }
  return n;
}

static void test_limit_above_100_is_refused() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.hub.set_power_limit(101, false);
  bench.run(5000);
  CHECK(g_air.sent.empty());
  CHECK(bench.radio_error.states == States{"power limit above 100%"});
  CHECK_EQ(count_log("not sent -> power limit above 100%"), 1);
}

static void test_repeated_failure_is_logged_once() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run(50000);
  CHECK_EQ(count_log("failed: reason=no response"), 1);
  CHECK_EQ(count_log("failed again: no response"), 2);
}

static void test_limit_confirmation_from_another_inverter_is_ignored() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake}, 60000);
  bench.hub.set_power_limit(50, false);
  g_air.replies.push_back({500, WORK_CHANNEL, make_packet(0xD1, HMS_SERIAL_2, 0x81, {0, 0, 0x0B, 0})});
  bench.run(5000);
  CHECK(g_air.replies.empty());
  CHECK(bench.radio_error.states == States{"no confirmation"});
}

// --- Scheduling ---------------------------------------------------------------------------------

static void test_slow_inverters_do_not_starve_the_last_one() {
  // A poll of the silent one takes longer than the update interval.
  FakeInverter silent(HMS_SERIAL);
  FakeInverter fake(HMS_SERIAL_2);
  silent.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&silent, &fake}, 2000);
  bench.run(60000);
  CHECK(fake.telemetry_requests >= 15);
}

static void test_every_inverter_is_polled_once_per_interval() {
  FakeInverter first(HMS_SERIAL);
  FakeInverter second(HMS_SERIAL_2);
  HmsBench bench(HMS_2CH_LAYOUT, {&first, &second});
  bench.run(10 * 15000 + 5000);
  CHECK_EQ(first.telemetry_requests, 10);
  CHECK_EQ(second.telemetry_requests, 10);
}

static void test_constant_power_limits_do_not_block_polls() {
  FakeInverter silent(HMS_SERIAL);
  FakeInverter fake(HMS_SERIAL_2);
  silent.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&silent, &fake});
  for (int second = 0; second < 155; second++) {
    bench.hub.set_power_limit(50, false);
    bench.run(1000);
  }
  CHECK(fake.telemetry_requests >= 9);
  CHECK(g_air.count(OP_POWER_LIMIT) >= 9);
}

static void test_power_limit_goes_to_the_first_inverter() {
  FakeInverter first(HMS_SERIAL);
  FakeInverter second(HMS_SERIAL_2);
  HmsBench bench(HMS_2CH_LAYOUT, {&first, &second});
  bench.run(15001);  // polling the first inverter; the second is next
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(first.limit_requests, 1);
  CHECK_EQ(second.limit_requests, 0);
  CHECK_EQ(second.telemetry_requests, 1);
}

static void test_power_limit_of_each_inverter() {
  FakeInverter first(HMS_SERIAL);
  FakeInverter second(HMS_SERIAL_2);
  HmsBench bench(HMS_2CH_LAYOUT, {&first, &second});
  number::Number numbers[2];
  bench.inverters[0].set_power_limit_number(&numbers[0]);
  bench.inverters[1].set_power_limit_number(&numbers[1]);
  bench.inverters[1].set_power_limit(30, false);
  bench.run(3000);
  CHECK_EQ(first.limit_requests, 0);
  CHECK_EQ(second.limit_requests, 1);
  CHECK(numbers[0].states.empty());
  CHECK(numbers[1].states == std::vector<float>{30.0f});

  // Both at once: neither replaces the other.
  bench.inverters[0].set_power_limit(40, false);
  bench.inverters[1].set_power_limit(60, false);
  bench.run(3000);
  CHECK(numbers[0].states == std::vector<float>{40.0f});
  CHECK((numbers[1].states == std::vector<float>{30.0f, 60.0f}));
}

static void test_constant_power_limits_do_not_block_another_inverters_limit() {
  FakeInverter first(HMS_SERIAL);
  FakeInverter second(HMS_SERIAL_2);
  first.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&first, &second}, 60000);
  bench.inverters[1].set_power_limit(50, false);
  for (int i = 0; i < 100; i++) {
    bench.inverters[0].set_power_limit(50, false);
    bench.run(100);
  }
  CHECK_EQ(second.limit_requests, 1);
}

static void test_power_limit_changed_while_one_is_sent() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  number::Number limit;
  bench.inverters[0].set_power_limit_number(&limit);
  bench.inverters[0].set_power_limit(50, false);
  bench.run(20);  // on air
  CHECK(!g_air.sent.empty());
  bench.inverters[0].set_power_limit(70, false);
  bench.run(5000);
  CHECK_EQ(fake.limit_requests, 2);
  CHECK((limit.states == std::vector<float>{50.0f, 70.0f}));
}

static void test_power_limit_goes_before_waiting_polls() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run(14999);
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(g_air.sent[1].data[0], OP_POWER_LIMIT);
  CHECK_EQ(fake.telemetry_requests, 1);
}

// --- Clock --------------------------------------------------------------------------------------

static void test_polls_wait_for_the_clock() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  g_clock_set = false;
  bench.run(50000);
  CHECK_EQ(g_air.sent.size(), 0);
  CHECK(bench.hub.test_warning());
  CHECK_EQ(bench.hub.test_warning_count(), 1);
  CHECK(std::string(bench.inverters[0].get_last_error()) == "clock not set");

  // A power limit carries no time.
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK_EQ(fake.telemetry_requests, 0);

  g_clock_set = true;
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 1);
  CHECK(!bench.hub.test_warning());
  const Transmission &request = g_air.sent.back();
  CHECK_EQ(get32(&request.data[12]), EPOCH + request.at / 1000);
}

static void test_poll_without_time_sends_the_uptime() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  g_clock_set = false;
  bench.hub.set_poll_without_time(true);
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 1);
  CHECK_EQ(get32(&g_air.sent.back().data[12]), 15);
  CHECK(!bench.hub.test_warning());
  // Polled and answered, but with no wall-clock time to report.
  CHECK(!bench.entities[0].status.states.empty());
  CHECK(bench.entities[0].last_seen.states.empty());
}

// --- Status -------------------------------------------------------------------------------------

static void test_inverter_that_never_answers_goes_offline_once() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run(59000);
  CHECK(bench.entities[0].status.states.empty());
  bench.run(120000);
  CHECK(bench.entities[0].status.states == States{"offline"});
  CHECK(bench.entities[0].producing.states == std::vector<bool>{false});
  CHECK(bench.entities[0].last_seen.states.empty());
}

static void test_status_follows_the_inverter() {
  FakeInverter fake(HMS_SERIAL);
  fake.telemetry = [](int n) { return make_fragments(HMS_SERIAL, hms_record(n == 1 ? 3300 : 0)); };
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run(35000);  // answers at 15 s (producing) and 30 s (no output)
  fake.powered = false;
  bench.run(50000);
  CHECK((bench.entities[0].status.states == States{"online", "online"}));
  bench.run(60000);
  CHECK((bench.entities[0].status.states == States{"online", "online", "offline"}));
  CHECK((bench.entities[0].producing.states == std::vector<bool>{true, false, false}));
  // EPOCH is 2027-01-15 08:00:00 UTC. Going offline does not move it.
  CHECK((bench.entities[0].last_seen.states == States{"2027-01-15T08:00:15Z", "2027-01-15T08:00:30Z"}));

  // Back: moved to our frequency again, and online.
  const int channel_changes = g_air.count(OP_CHANNEL_CHANGE);
  fake.powered = true;
  bench.run(15000);
  CHECK((bench.entities[0].status.states == States{"online", "online", "offline", "online"}));
  CHECK_EQ(g_air.count(OP_CHANNEL_CHANGE), channel_changes + 1);
}

static void test_offline_timeout_survives_the_clock_rollover() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  const auto offline_count = [&bench] {
    int n = 0;
    for (const std::string &state : bench.entities[0].status.states) {
      n += state == "offline";
    }
    return n;
  };
  g_now_ms = 0U - 100000;  // millis() restarts from 0 after 49.7 days
  bench.run(40000);
  CHECK(bench.entities[0].status.states.back() == "online");
  const int before = offline_count();
  bench.run(100000);
  CHECK(g_now_ms < 100000);
  CHECK_EQ(offline_count(), before);
  fake.powered = false;
  bench.run(90000);
  CHECK_EQ(offline_count(), before + 1);
}

// AC over DC power in percent, and 0 without DC power.
static void test_efficiency() {
  Bytes record(HMS_2CH_LAYOUT.record_len);
  const auto put = [&record](uint8_t offset, uint16_t value) {
    record[offset] = value >> 8;
    record[offset + 1] = value & 0xFF;
  };
  FakeInverter fake(HMS_SERIAL);
  fake.fragments = make_fragments(HMS_SERIAL, record);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  sensor::Sensor efficiency;
  bench.inverters[0].set_efficiency_sensor(&efficiency);
  bench.run_poll();
  CHECK(efficiency.states == std::vector<float>{0.0f});
  put(HMS_2CH_LAYOUT.channels[0].dc_power, 1200);
  put(HMS_2CH_LAYOUT.channels[1].dc_power, 800);
  put(HMS_2CH_LAYOUT.ac_power, 1900);
  fake.fragments = make_fragments(HMS_SERIAL, record);
  bench.run_poll();
  CHECK_EQ(efficiency.states.size(), 2);
  CHECK(std::fabs(efficiency.states.back() - 95.0f) < 0.01f);
}

// A sensor for an input the model does not have reports unknown, not the 0 it decodes to.
static void test_missing_inputs_report_unknown() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  sensor::Sensor inputs[HM_MAX_CHANNELS][6];
  for (uint8_t i = 0; i < HM_MAX_CHANNELS; i++) {
    bench.inverters[0].set_channel_dc_voltage_sensor(i + 1, &inputs[i][0]);
    bench.inverters[0].set_channel_dc_current_sensor(i + 1, &inputs[i][1]);
    bench.inverters[0].set_channel_dc_power_sensor(i + 1, &inputs[i][2]);
    bench.inverters[0].set_channel_yield_today_sensor(i + 1, &inputs[i][3]);
    bench.inverters[0].set_channel_yield_total_sensor(i + 1, &inputs[i][4]);
    bench.inverters[0].set_channel_irradiation_sensor(i + 1, &inputs[i][5]);
    bench.inverters[0].set_channel_panel_power(i + 1, 400 + i);
  }
  bench.run_poll();
  for (uint8_t i = 0; i < HM_MAX_CHANNELS; i++) {
    for (const sensor::Sensor &sensor : inputs[i]) {
      CHECK_EQ(sensor.states.size(), 1);
      CHECK(!sensor.states.empty() && std::isnan(sensor.states[0]) == (i >= 2));
    }
  }
}

static void check_state(const char *name, const sensor::Sensor &sensor, float expected) {
  if (sensor.states != std::vector<float>{expected}) {
    std::printf("FAIL %s: %s did not get %g once\n", g_test, name, expected);
    g_failures++;
  }
}

// Every field of the record holds a different value, so a value published on the wrong sensor shows.
static void test_every_value_reaches_its_sensor() {
  Bytes record(HMS_4CH_LAYOUT.record_len);
  for (size_t i = 0; i < record.size(); i += 2) {
    record[i] = (1000 + i) >> 8;
    record[i + 1] = (1000 + i) & 0xFF;
  }
  HmTelemetry expected;
  CHECK(hm_parse_realtime_payload(HMS_4CH_LAYOUT, record.data(), record.size(), &expected));
  FakeInverter fake(HMS_SERIAL);
  fake.fragments = make_fragments(HMS_SERIAL, record);
  HmsBench bench(HMS_4CH_LAYOUT, {&fake});
  HoymilesInverter &inverter = bench.inverters[0];
  sensor::Sensor ac_voltage, ac_current, ac_frequency, reactive_power, power_factor, temperature, yield_today,
      yield_total;
  inverter.set_ac_voltage_sensor(&ac_voltage);
  inverter.set_ac_current_sensor(&ac_current);
  inverter.set_ac_frequency_sensor(&ac_frequency);
  inverter.set_reactive_power_sensor(&reactive_power);
  inverter.set_power_factor_sensor(&power_factor);
  inverter.set_temperature_sensor(&temperature);
  inverter.set_yield_today_sensor(&yield_today);
  inverter.set_yield_total_sensor(&yield_total);
  sensor::Sensor inputs[HM_MAX_CHANNELS][6];
  for (uint8_t i = 0; i < HM_MAX_CHANNELS; i++) {
    inverter.set_channel_dc_voltage_sensor(i + 1, &inputs[i][0]);
    inverter.set_channel_dc_current_sensor(i + 1, &inputs[i][1]);
    inverter.set_channel_dc_power_sensor(i + 1, &inputs[i][2]);
    inverter.set_channel_yield_today_sensor(i + 1, &inputs[i][3]);
    inverter.set_channel_yield_total_sensor(i + 1, &inputs[i][4]);
    inverter.set_channel_irradiation_sensor(i + 1, &inputs[i][5]);
    inverter.set_channel_panel_power(i + 1, 400 + i);
  }
  bench.run_poll();
  check_state("ac_power", bench.entities[0].ac_power, expected.ac_power);
  check_state("ac_voltage", ac_voltage, expected.ac_voltage);
  check_state("ac_current", ac_current, expected.ac_current);
  check_state("ac_frequency", ac_frequency, expected.ac_frequency);
  check_state("reactive_power", reactive_power, expected.reactive_power);
  check_state("power_factor", power_factor, expected.power_factor);
  check_state("temperature", temperature, expected.temperature);
  check_state("yield_today", yield_today, expected.yield_today);
  check_state("yield_total", yield_total, expected.yield_total);
  for (uint8_t i = 0; i < HM_MAX_CHANNELS; i++) {
    const HmChannelData &data = expected.channels[i];
    check_state("dc_voltage", inputs[i][0], data.dc_voltage);
    check_state("dc_current", inputs[i][1], data.dc_current);
    check_state("dc_power", inputs[i][2], data.dc_power);
    check_state("channel yield_today", inputs[i][3], data.yield_today);
    check_state("channel yield_total", inputs[i][4], data.yield_total);
    check_state("irradiation", inputs[i][5], data.dc_power / (400 + i) * 100.0f);
  }
}

// --- Device info --------------------------------------------------------------------------------

// The replies documented in OpenDTU's DevInfoParser.cpp.
static const Bytes FIRMWARE_RECORD = {0x27, 0x1C, 0x07, 0xE5, 0x04, 0x01, 0x07, 0x2D, 0, 1, 0, 0, 0, 0};
static const Bytes HARDWARE_RECORD = {0x27, 0x1C, 0x10, 0x12, 0x71, 0x01, 1, 0, 0x0A, 0, 0x20, 1, 0, 0};

struct DevInfoEntities {
  explicit DevInfoEntities(HoymilesInverter &inverter) {
    inverter.set_hardware_model_text_sensor(&model);
    inverter.set_hardware_part_number_text_sensor(&part_number);
    inverter.set_hardware_version_text_sensor(&hardware_version);
    inverter.set_firmware_version_text_sensor(&firmware_version);
    inverter.set_firmware_build_date_text_sensor(&build_date);
    inverter.set_bootloader_version_text_sensor(&bootloader_version);
  }
  text_sensor::TextSensor model, part_number, hardware_version, firmware_version, build_date, bootloader_version;
};

static void answer_dev_info(FakeInverter &fake) {
  fake.dev_info[HM_DEV_INFO_ALL] = make_fragments(fake.serial, FIRMWARE_RECORD);
  fake.dev_info[HM_DEV_INFO_SIMPLE] = make_fragments(fake.serial, HARDWARE_RECORD);
}

template<typename Hub> static void check_dev_info(uint64_t serial, const HmModelLayout &layout, Bytes telemetry) {
  FakeInverter fake(serial);
  fake.fragments = make_fragments(serial, std::move(telemetry));
  answer_dev_info(fake);
  Bench<Hub> bench(layout, {&fake});
  DevInfoEntities info(bench.inverters[0]);
  bench.run(3 * 15000 + 6000);
  // Read once, after the first telemetry.
  CHECK((fake.dev_info_requests == std::vector<uint8_t>{HM_DEV_INFO_ALL, HM_DEV_INFO_SIMPLE}));
  CHECK_EQ(fake.telemetry_requests, 3);
  CHECK(info.model.states == States{"HMS-2000-4T"});
  CHECK(info.part_number.states == States{"269644033"});
  CHECK(info.hardware_version.states == States{"01.00"});
  CHECK(info.firmware_version.states == States{"1.0.12"});
  CHECK(info.build_date.states == States{"2021-10-25 18:37:00"});
  CHECK(info.bootloader_version.states == States{"0.0.1"});
  // Not telemetry: nothing else is published with it.
  CHECK_EQ(bench.entities[0].status.states.size(), 3);
  CHECK(!g_air.listening);
  CHECK(!bench.hub.test_loop_enabled());
}

static void test_hms_dev_info_is_read_once() {
  check_dev_info<HoymilesDtuCmt>(HMS_SERIAL, HMS_2CH_LAYOUT, hms_record());
}

static void test_hm_dev_info_is_read_once() {
  check_dev_info<HoymilesDtuRf24>(HM_SERIAL, HM_4CH_LAYOUT, Bytes(HM_4CH_LAYOUT.record_len));
}

static void test_only_the_dev_info_with_a_sensor_is_read() {
  FakeInverter fake(HMS_SERIAL);
  answer_dev_info(fake);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  text_sensor::TextSensor model;
  bench.run_poll();
  CHECK(fake.dev_info_requests.empty());
  bench.inverters[0].set_hardware_model_text_sensor(&model);
  bench.run_poll();
  CHECK(fake.dev_info_requests == std::vector<uint8_t>{HM_DEV_INFO_SIMPLE});
  CHECK(model.states == States{"HMS-2000-4T"});
}

static void test_dev_info_is_not_asked_from_a_silent_inverter() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  DevInfoEntities info(bench.inverters[0]);
  bench.run_poll();
  CHECK_EQ(g_air.count(OP_TELEMETRY), 3);
  for (const Transmission &tx : g_air.sent) {
    CHECK(tx.data[0] != OP_TELEMETRY || tx.data[10] == HM_REAL_TIME_RUN_DATA_DEBUG);
  }
}

// Unanswered device info leaves telemetry, status and the last error alone, and is asked for again.
static void test_missing_dev_info_is_retried_after_the_next_poll() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  DevInfoEntities info(bench.inverters[0]);
  bench.run_poll();
  CHECK(info.model.states.empty());
  CHECK(std::string(bench.inverters[0].get_last_error()).empty());
  CHECK_EQ(count_log("failed: reason="), 0);
  CHECK(!bench.hub.test_loop_enabled());
  // The hardware record is a placeholder at first.
  answer_dev_info(fake);
  Bytes placeholder = HARDWARE_RECORD;
  put32(&placeholder[2], 124097);
  fake.dev_info[HM_DEV_INFO_SIMPLE] = make_fragments(HMS_SERIAL, placeholder);
  bench.run_poll();
  CHECK_EQ(info.firmware_version.states.size(), 1);
  CHECK(info.model.states.empty());
  answer_dev_info(fake);
  bench.run_poll();
  CHECK_EQ(info.firmware_version.states.size(), 1);
  CHECK(info.model.states == States{"HMS-2000-4T"});
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 3);
}

static void test_unknown_part_number_is_logged() {
  FakeInverter fake(HMS_SERIAL);
  answer_dev_info(fake);
  Bytes record = HARDWARE_RECORD;
  put32(&record[2], 0x10999901);
  fake.dev_info[HM_DEV_INFO_SIMPLE] = make_fragments(HMS_SERIAL, record);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  DevInfoEntities info(bench.inverters[0]);
  bench.run_poll();
  CHECK(info.model.states == States{"unknown"});
  CHECK_EQ(count_log("unknown hardware part number: 0x10999901"), 1);
}

// Polls that never catch up with the update interval must not hold device info back.
static void test_dev_info_is_read_on_an_overloaded_hub() {
  FakeInverter silent(HMS_SERIAL);
  FakeInverter fake(HMS_SERIAL_2);
  silent.powered = false;
  answer_dev_info(fake);
  HmsBench bench(HMS_2CH_LAYOUT, {&silent, &fake}, 2000);
  DevInfoEntities info(bench.inverters[1]);
  bench.run(30000);
  CHECK_EQ(info.firmware_version.states.size(), 1);
  CHECK_EQ(info.model.states.size(), 1);
}

// --- Grid profile -------------------------------------------------------------------------------

template<typename Hub> static void check_grid_profile(uint64_t serial, const HmModelLayout &layout) {
  FakeInverter fake(serial);
  fake.fragments = make_fragments(serial, Bytes(layout.record_len));
  Bytes record(139, 0x5A);  // the longest that OpenDTU documents: with the CRC16, nine fragments
  record[0] = 0x03;
  record[1] = 0x00;
  record[2] = 0x20;
  record[3] = 0x01;
  record.back() = 0xC4;
  fake.dev_info[HM_GRID_PROFILE] = make_fragments(serial, record);
  CHECK_EQ(fake.dev_info[HM_GRID_PROFILE].size(), 9);
  Bench<Hub> bench(layout, {&fake});
  bench.run_poll();
  CHECK(fake.dev_info_requests.empty());
  // Read and logged once each time a log client connects.
  for (size_t connections = 1; connections <= 2; connections++) {
    bench.hub.dump_config();
    bench.run_poll();
    bench.run_poll();
    CHECK(fake.dev_info_requests == std::vector<uint8_t>(connections, HM_GRID_PROFILE));
    CHECK_EQ(count_log("Grid profile "), connections);
  }
  std::string hex = ": 03002001";
  for (size_t i = 5; i < record.size(); i++) {
    hex += "5A";
  }
  CHECK_EQ(count_log((hex + "C4").c_str()), 2);
  CHECK(!bench.hub.test_loop_enabled());
}

static void test_grid_profile_sensors() {
  FakeInverter fake(HMS_SERIAL);
  fake.dev_info[HM_GRID_PROFILE] = make_fragments(HMS_SERIAL, Bytes(8));  // not known yet: asked for again
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  text_sensor::TextSensor name, version;
  bench.inverters[0].set_grid_profile_text_sensor(&name);
  bench.inverters[0].set_grid_profile_version_text_sensor(&version);
  bench.run_poll();
  CHECK(name.states.empty());
  CHECK_EQ(count_log("Grid profile "), 0);
  fake.dev_info[HM_GRID_PROFILE] = make_fragments(HMS_SERIAL, {0x03, 0x00, 0x20, 0x01, 0x20, 0x00, 0x00, 0x01});
  bench.run_poll();
  bench.run_poll();
  CHECK_EQ(fake.dev_info_requests.size(), 2);
  CHECK(name.states == States{"DE - VDE-AR-N 4105:2018"});
  CHECK(version.states == States{"2.0.1"});
  CHECK_EQ(count_log(": 0300200120000001"), 1);
}

static void test_unknown_grid_profile() {
  FakeInverter fake(HMS_SERIAL);
  fake.dev_info[HM_GRID_PROFILE] = make_fragments(HMS_SERIAL, {0x99, 0x01, 0x20, 0x00, 0x20, 0x00, 0x00, 0x01});
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  text_sensor::TextSensor name;
  bench.inverters[0].set_grid_profile_text_sensor(&name);
  bench.run_poll();
  CHECK(name.states == States{"unknown"});
  CHECK_EQ(count_log(": 9901200020000001"), 1);
}

static void test_hms_grid_profile() { check_grid_profile<HoymilesDtuCmt>(HMS_SERIAL, HMS_2CH_LAYOUT); }
static void test_hm_grid_profile() { check_grid_profile<HoymilesDtuRf24>(HM_SERIAL, HM_4CH_LAYOUT); }

// --- Alarm log ----------------------------------------------------------------------------------

static void add_alarm(Bytes &log, uint16_t id, uint8_t number) {
  log.insert(log.end(),
             {static_cast<uint8_t>(id >> 8), static_cast<uint8_t>(id), 0, number, 0x10, 0, 0, 0, 0, 0, 0, 0});
}

template<typename Hub> static void check_last_alarm(uint64_t serial, const HmModelLayout &layout) {
  FakeInverter fake(serial);
  Bytes record(layout.record_len);
  fake.fragments = make_fragments(serial, record);
  Bench<Hub> bench(layout, {&fake});
  text_sensor::TextSensor alarm;
  bench.inverters[0].set_last_alarm_text_sensor(&alarm);
  // Without an answer it is asked for again.
  bench.run_poll();
  CHECK(alarm.states.empty());
  Bytes log = {0, 1};
  add_alarm(log, 1, 1);
  fake.dev_info[HM_ALARM_LOG] = make_fragments(serial, log);
  bench.run_poll();
  CHECK(alarm.states == States{""});
  CHECK_EQ(count_log("Alarm log "), 1);
  // Then only when the event count changes. A full log needs twelve fragments.
  for (uint8_t number = 2; number <= 15; number++) {
    add_alarm(log, number == 14 ? 147 : 2, number);
  }
  fake.dev_info[HM_ALARM_LOG] = make_fragments(serial, log);
  CHECK_EQ(fake.dev_info[HM_ALARM_LOG].size(), 12);
  fake.dev_info_requests.clear();
  bench.run_poll();
  CHECK(fake.dev_info_requests.empty());
  record[layout.event_code + 1] = 15;
  fake.fragments = make_fragments(serial, record);
  bench.run_poll();
  bench.run_poll();
  CHECK(fake.dev_info_requests == std::vector<uint8_t>{HM_ALARM_LOG});
  CHECK((alarm.states == States{"", "Grid: Power grid outage"}));
  // Or when a log client connects: read and logged once more.
  CHECK_EQ(count_log("Alarm log "), 2);
  bench.hub.dump_config();
  bench.run_poll();
  bench.run_poll();
  CHECK_EQ(std::count(fake.dev_info_requests.begin(), fake.dev_info_requests.end(), HM_ALARM_LOG), 2);
  CHECK_EQ(count_log("Alarm log "), 3);
  CHECK(!bench.hub.test_loop_enabled());
}

static void test_alarm_log_is_logged() {
  FakeInverter fake(HMS_SERIAL);
  fake.fragments = make_fragments(HMS_SERIAL, Bytes(HMS_2CH_LAYOUT.record_len));
  Bytes log = {
      0,    1,                                                //
      0x00, 0x01, 0, 12, 0x5E, 0x03, 0x5E, 0x03, 0, 0, 0, 0,  // 06:41:07
      0x10, 0x93, 0, 13, 0xA8, 0xBF, 0x00, 0x01, 0, 0, 0, 0,  // 11:59:59 to 12:00:01
      0x20, 0x93, 0, 14, 0xA8, 0xBF, 0x00, 0x00, 0, 0, 0, 0,  // 23:59:59, not ended
      0x00, 0x00, 0, 0,  0x00, 0x00, 0x00, 0x00, 0, 0, 0, 0,  // empty
      0x0F, 0xFF, 0, 15, 0x00, 0x00, 0x00, 0x01, 0, 0, 0, 0,  // not a known id
  };
  fake.dev_info[HM_ALARM_LOG] = make_fragments(HMS_SERIAL, log);
  const auto poll = [&fake](int32_t offset) {
    g_log.clear();
    g_timezone_offset = offset;
    HmsBench bench(HMS_2CH_LAYOUT, {&fake});
    text_sensor::TextSensor alarm;
    bench.inverters[0].set_last_alarm_text_sensor(&alarm);
    bench.run_poll();
    g_timezone_offset = 0;
  };
  poll(0);
  CHECK_EQ(count_log("  #"), 4);
  CHECK_EQ(count_log("  #12 06:41:07-06:41:07 Inverter start"), 1);
  CHECK_EQ(count_log("  #13 11:59:59-12:00:01 Grid: Power grid outage"), 1);
  CHECK_EQ(count_log("  #14 23:59:59-ongoing Grid: Power grid outage"), 1);
  CHECK_EQ(count_log("  #15 00:00:00-00:00:01 Unknown alarm 4095"), 1);
  // Past midnight in both directions.
  poll(3600);
  CHECK_EQ(count_log("  #14 00:59:59-ongoing"), 1);
  poll(-3600);
  CHECK_EQ(count_log("  #15 23:00:00-23:00:01"), 1);
  CHECK_EQ(count_log("  No alarm"), 0);
  // Without any entry, then with only an empty one.
  for (const size_t len : {2, 2 + 12}) {
    log.assign(len, 0);
    fake.dev_info[HM_ALARM_LOG] = make_fragments(HMS_SERIAL, log);
    poll(0);
    CHECK_EQ(count_log("  #"), 0);
    CHECK_EQ(count_log("  No alarm"), 1);
  }
}

static void test_hms_last_alarm() { check_last_alarm<HoymilesDtuCmt>(HMS_SERIAL, HMS_2CH_LAYOUT); }
static void test_hm_last_alarm() { check_last_alarm<HoymilesDtuRf24>(HM_SERIAL, HM_4CH_LAYOUT); }

// --- Radio module versions ----------------------------------------------------------------------

template<typename Hub> static void check_rf_info(uint64_t serial, const HmModelLayout &layout) {
  FakeInverter fake(serial);
  fake.fragments = make_fragments(serial, Bytes(layout.record_len));
  Bench<Hub> bench(layout, {&fake});
  text_sensor::TextSensor hardware, firmware;
  bench.run_poll();
  CHECK_EQ(fake.rf_info_requests, 0);
  bench.inverters[0].set_rf_hardware_version_text_sensor(&hardware);
  bench.inverters[0].set_rf_firmware_version_text_sensor(&firmware);
  bench.run_poll();
  CHECK(fake.rf_info_requests > 0);
  CHECK(hardware.states.empty());
  // Asked for again, and only until it is there. Telemetry goes on after it.
  fake.rf_info = {make_packet(0x86, serial, 0x02, {0x11, 0x61, 0, 0, 0, 0, 1, 2, 3, 4, 0x10, 0x2A, 0, 0xFF})};
  fake.rf_info_requests = 0;
  const int polls = fake.telemetry_requests;
  bench.run_poll();
  bench.run_poll();
  CHECK_EQ(fake.rf_info_requests, 1);
  CHECK_EQ(fake.telemetry_requests, polls + 2);
  CHECK(hardware.states == States{"01.02.03.04"});
  CHECK(firmware.states == States{"10.2a.00.ff"});
  CHECK(!bench.hub.test_loop_enabled());
}

static void test_hms_rf_info() { check_rf_info<HoymilesDtuCmt>(HMS_SERIAL, HMS_2CH_LAYOUT); }
static void test_hm_rf_info() { check_rf_info<HoymilesDtuRf24>(HM_SERIAL, HM_4CH_LAYOUT); }

// An inverter that never tells is not asked forever, and stays online.
static void test_rf_info_is_given_up() {
  FakeInverter fake(HMS_SERIAL);
  fake.rf_info = {make_packet(0x86, HMS_SERIAL, 0, {})};
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  text_sensor::TextSensor hardware;
  bench.inverters[0].set_rf_hardware_version_text_sensor(&hardware);
  for (int i = 0; i < 5; i++) {
    bench.run_poll();
  }
  const int requests = fake.rf_info_requests;
  CHECK(requests >= 5);
  bench.run_poll();
  bench.run_poll();
  CHECK_EQ(fake.rf_info_requests, requests);
  CHECK(hardware.states.empty());
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 7);
  CHECK(bench.inverters[0].is_online());
}

// --- Power limit in use -------------------------------------------------------------------------

static Bytes power_limit_record(uint16_t permille) {
  Bytes record(14);
  record[2] = permille >> 8;
  record[3] = permille & 0xFF;
  return record;
}

static void test_power_limit_is_read() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  sensor::Sensor limit;
  bench.inverters[0].set_power_limit_sensor(&limit);
  // Without an answer it is asked for again.
  bench.run_poll();
  CHECK(limit.states.empty());
  fake.dev_info[HM_SYSTEM_CONFIG] = make_fragments(HMS_SERIAL, power_limit_record(1000));
  fake.dev_info_requests.clear();
  bench.run_poll();
  CHECK_EQ(limit.states.size(), 1);
  CHECK(limit.states.back() == 100.0f);
  // Then every two minutes.
  bench.run(110000);
  CHECK_EQ(fake.dev_info_requests.size(), 1);
  bench.run(20000);
  CHECK(fake.dev_info_requests == std::vector<uint8_t>(2, HM_SYSTEM_CONFIG));

  // An accepted limit shows at once, and is read four minutes later.
  bench.hub.set_power_limit(50, false);
  bench.run(6000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK_EQ(limit.states.size(), 3);
  CHECK(limit.states.back() == 50.0f);
  fake.dev_info[HM_SYSTEM_CONFIG] = make_fragments(HMS_SERIAL, power_limit_record(505));
  bench.run(230000);
  CHECK_EQ(fake.dev_info_requests.size(), 2);
  bench.run(25000);
  CHECK_EQ(fake.dev_info_requests.size(), 3);
  CHECK(limit.states.back() == 50.5f);

  // A rejected one does not show.
  fake.limit_status = 1;
  bench.hub.set_power_limit(20, false);
  bench.run(6000);
  CHECK_EQ(limit.states.size(), 4);
}

static void test_power_limit_number_shows_the_limit_in_use() {
  FakeInverter fake(HMS_SERIAL);
  fake.dev_info[HM_SYSTEM_CONFIG] = make_fragments(HMS_SERIAL, power_limit_record(1000));
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  number::Number limit;
  bench.inverters[0].set_power_limit_number(&limit);  // read for it, without the sensor
  bench.run_poll();
  CHECK(limit.states == std::vector<float>{100.0f});
  // Not published unless the inverter accepts it.
  fake.limit_status = 1;
  bench.inverters[0].set_power_limit(20, false);
  bench.run(3000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK_EQ(limit.states.size(), 1);
}

static void test_power_limit_in_watts() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  fake.dev_info[HM_SYSTEM_CONFIG] = make_fragments(HMS_SERIAL, power_limit_record(505));
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  sensor::Sensor percent;
  number::Number watts;
  bench.inverters[0].set_rated_power(800);
  bench.inverters[0].set_power_limit_sensor(&percent);
  bench.inverters[0].set_power_limit_number(&watts);
  bench.hub.setup();
  CHECK(watts.states == std::vector<float>{800.0f});
  // The inverter reports percent.
  fake.powered = true;
  bench.run_poll();
  CHECK_EQ(watts.states.size(), 2);
  CHECK_NEAR(watts.states.back(), 404.0f);

  bench.inverters[0].set_power_limit_in_watts(200, false);
  bench.run(3000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK_EQ(count_log("200.0 W (non-persistent)"), 1);
  CHECK_NEAR(watts.states.back(), 200.0f);
  CHECK_NEAR(percent.states.back(), 25.0f);
  // A limit in percent shows on both as well.
  bench.inverters[0].set_power_limit(50, false);
  bench.run(3000);
  CHECK_NEAR(watts.states.back(), 400.0f);
  CHECK_NEAR(percent.states.back(), 50.0f);
}

static void test_rated_power_is_checked() {
  for (const uint16_t rated_power : {0, 800, 2000}) {
    g_log.clear();
    FakeInverter fake(HMS_SERIAL);
    fake.dev_info[HM_DEV_INFO_SIMPLE] = make_fragments(HMS_SERIAL, HARDWARE_RECORD);  // HMS-2000
    HmsBench bench(HMS_2CH_LAYOUT, {&fake});
    bench.inverters[0].set_rated_power(rated_power);
    bench.hub.dump_config();
    CHECK_EQ(count_log("rated power of"), 0);  // not known yet
    bench.run_poll();
    bench.run_poll();
    // Asked for once, without any hardware sensor.
    CHECK_EQ(std::count(fake.dev_info_requests.begin(), fake.dev_info_requests.end(), HM_DEV_INFO_SIMPLE),
             rated_power != 0);
    CHECK_EQ(count_log("rated power of 2000 W, but rated_power is 800"), rated_power == 800);
    // Again for each log client.
    bench.hub.dump_config();
    CHECK_EQ(count_log("rated power of"), rated_power == 800 ? 2 : 0);
  }
}

static void test_power_limit_in_watts_without_rated_power() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  number::Number percent;
  bench.inverters[0].set_power_limit_number(&percent);
  bench.inverters[0].set_power_limit_in_watts(200, false);
  bench.run(3000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK(percent.states.empty());
}

static void test_power_limit_from_an_output() {
  FakeInverter fake(HMS_SERIAL);
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  number::Number limit;
  bench.inverters[0].set_power_limit_number(&limit);
  bench.inverters[0].set_power_limit(NAN, false);
  bench.run(3000);
  CHECK(g_air.sent.empty());
  // Rounded to the tenth that goes on air.
  bench.inverters[0].set_power_limit(0.33333f * 100.0f, false);
  bench.run(3000);
  CHECK_EQ(fake.limit_requests, 1);
  CHECK_EQ(limit.states.size(), 1);
  CHECK_NEAR(limit.states.back(), 33.3f);
}

static void test_power_limit_number_defaults_to_100() {
  FakeInverter fake(HMS_SERIAL);
  fake.powered = false;
  fake.dev_info[HM_SYSTEM_CONFIG] = make_fragments(HMS_SERIAL, power_limit_record(400));
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  number::Number limit;
  sensor::Sensor sensor;
  bench.inverters[0].set_power_limit_number(&limit);
  bench.inverters[0].set_power_limit_sensor(&sensor);
  bench.hub.setup();
  bench.run_poll();
  CHECK(limit.states == std::vector<float>{100.0f});
  CHECK(sensor.states.empty());
  CHECK_EQ(g_air.count(OP_POWER_LIMIT), 0);  // only shown, not sent
  fake.powered = true;
  bench.run_poll();
  CHECK((limit.states == std::vector<float>{100.0f, 40.0f}));
  CHECK(sensor.states == std::vector<float>{40.0f});
}

// --- Record assembly ----------------------------------------------------------------------------

static void test_fragments_in_any_order_and_twice() {
  FakeInverter fake(HMS_SERIAL);
  const auto f = fake.fragments;
  fake.fragments = {f[2], f[0], f[0], f[1]};
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 1);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_missing_fragment_is_requested_again() {
  FakeInverter fake(HMS_SERIAL);
  const auto f = fake.fragments;
  // The second reply only brings what the first lacked: kept fragments must be reused.
  fake.telemetry = [f](int n) { return n == 1 ? std::vector<Bytes>{f[0], f[2]} : std::vector<Bytes>{f[1]}; };
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 2);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
  // The inverter answers on our frequency, so the re-request needs no channel change.
  CHECK_EQ(g_air.count(OP_CHANNEL_CHANGE), 1);
}

static void test_incomplete_record_gives_up() {
  FakeInverter fake(HMS_SERIAL);
  fake.fragments.pop_back();
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 3);
  CHECK(bench.entities[0].ac_power.states.empty());
  CHECK(std::string(bench.inverters[0].get_last_error()) == "incomplete response");
}

static void test_last_fragment_drops_higher_ids() {
  FakeInverter fake(HMS_SERIAL);
  const auto f = fake.fragments;
  const Bytes stray = make_packet(0x95, HMS_SERIAL, 5, Bytes(16));
  fake.fragments = {stray, f[0], f[1], f[2]};
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_id_after_the_last_fragment_is_ignored() {
  FakeInverter fake(HMS_SERIAL);
  const auto f = fake.fragments;
  const Bytes stray = make_packet(0x95, HMS_SERIAL, 5, Bytes(16));
  fake.fragments = {f[2], stray, f[0], f[1]};
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_record_with_bad_crc16_is_collected_afresh() {
  FakeInverter fake(HMS_SERIAL);
  const auto good = fake.fragments;
  auto mixed = good;
  mixed[1] = make_packet(0x95, HMS_SERIAL, 2, Bytes(16, 0xAA));  // valid CRC8, wrong record
  fake.telemetry = [good, mixed](int n) { return n == 1 ? mixed : good; };
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 2);
  CHECK(bench.entities[0].ac_power.states == std::vector<float>{330.0f});
}

// After a CRC16 failure, silence is judged as silence: a channel change before each retry, and
// "no response" at the end.
static void test_silence_after_bad_crc16_is_no_response() {
  FakeInverter fake(HMS_SERIAL);
  auto mixed = fake.fragments;
  mixed[1] = make_packet(0x95, HMS_SERIAL, 2, Bytes(16, 0xAA));
  fake.telemetry = [mixed](int n) { return n == 1 ? mixed : std::vector<Bytes>{}; };
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 4);
  CHECK_EQ(g_air.count(OP_CHANNEL_CHANGE), 3);
  CHECK(std::string(bench.inverters[0].get_last_error()) == "no response");
}

static void test_record_of_another_model_ends_the_poll() {
  FakeInverter fake(HMS_SERIAL);
  fake.fragments = make_fragments(HMS_SERIAL, Bytes(30));
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 1);
  CHECK(bench.entities[0].ac_power.states.empty());
  CHECK(std::string(bench.inverters[0].get_last_error()) == "record does not match model");
}

static void test_hms_replies_to_another_dtu_are_ignored() {
  FakeInverter fake(HMS_SERIAL);
  const auto f = fake.fragments;
  // Same inverter, other DTU: accepted, it would replace our second fragment and spoil the record.
  const Bytes foreign = make_packet(0x95, HMS_SERIAL, 2, Bytes(16, 0xAA), 0x80000000);
  fake.fragments = {f[0], f[1], foreign, f[2]};
  HmsBench bench(HMS_2CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 1);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

// --- HM (nRF24) ---------------------------------------------------------------------------------

// The HM-1200 capture from test_protocol.cpp.
static std::vector<Bytes> hm1200_fragments() {
  return {
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x01, 0x00, 0x01, 0x01, 0x70,
       0x00, 0x15, 0x00, 0x01, 0x00, 0x4D, 0x00, 0x05, 0x00, 0x06, 0xC6, 0xD6, 0xAE},
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x02, 0x00, 0x00, 0x07, 0x58,
       0x00, 0x09, 0x00, 0x00, 0x01, 0x6D, 0x00, 0x01, 0x00, 0x14, 0x00, 0x05, 0xBD},
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x03, 0x00, 0x49, 0x00, 0x00,
       0x33, 0x83, 0x00, 0x06, 0x8D, 0xA7, 0x00, 0x00, 0x00, 0x09, 0x09, 0x40, 0x03},
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x84, 0x13, 0x87, 0x00, 0x98,
       0x00, 0xC6, 0x00, 0x06, 0x02, 0x63, 0x01, 0x0F, 0x00, 0x03, 0x86, 0x4B, 0x7C},
  };
}

static void test_hm_poll() {
  FakeInverter fake(HM_SERIAL);
  fake.fragments = hm1200_fragments();
  HmBench bench(HM_4CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(g_air.sent.size(), 1);  // no channel change on nRF24
  CHECK_EQ(g_air.sent[0].data[0], OP_TELEMETRY);
  CHECK(bench.entities[0].ac_power.states.size() == 1 &&
        std::fabs(bench.entities[0].ac_power.states[0] - 15.2f) < 0.01f);
  CHECK(!g_air.listening);
  CHECK(!bench.hub.test_loop_enabled());
}

static void test_hm_acquisition_sweeps_the_channels() {
  FakeInverter fake(HM_SERIAL);
  fake.powered = false;
  HmBench bench(HM_4CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(g_air.sent.size(), 30);
  for (size_t i = 5; i < g_air.sent.size(); i++) {
    CHECK_EQ(g_air.sent[i].channel, g_air.sent[i - 5].channel);
    CHECK(g_air.sent[i].channel != g_air.sent[i - 1].channel);
  }
  CHECK(std::string(bench.inverters[0].get_last_error()) == "no ack");
}

static void test_hm_missing_fragment_is_requested_again() {
  FakeInverter fake(HM_SERIAL);
  const auto f = hm1200_fragments();
  fake.telemetry = [f](int n) { return n == 1 ? std::vector<Bytes>{f[0], f[1], f[3]} : std::vector<Bytes>{f[2]}; };
  HmBench bench(HM_4CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 2);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

// Ahoy's schedule: listen on TX+3, swing between +3 and +2 every 5 ms for 85 ms, then walk backwards.
static void test_hm_rx_channel_schedule() {
  FakeInverter fake(HM_SERIAL);
  fake.fragments = {};  // ACKs the request, never answers
  HmBench bench(HM_4CH_LAYOUT, {&fake});
  bench.run(15600);  // the first poll and its 520 ms receive window
  const auto index = [](uint8_t channel) {
    return std::find(std::begin(HM_RF_CHANNELS), std::end(HM_RF_CHANNELS), channel) - HM_RF_CHANNELS;
  };
  const auto &rx = g_air.rx_channels;
  CHECK(rx.size() > 20);
  const long tx = index(g_air.sent[0].channel);
  CHECK_EQ(index(rx[0].second), (tx + 3) % 5);
  for (size_t i = 1; i < rx.size(); i++) {
    CHECK(rx[i].first - rx[i - 1].first >= 5);
    const long previous = index(rx[i - 1].second);
    if (rx[i].first - rx[0].first <= 85) {
      CHECK_EQ(index(rx[i].second), previous == (tx + 3) % 5 ? (tx + 2) % 5 : (tx + 3) % 5);
    } else {
      CHECK_EQ(index(rx[i].second), (previous + 4) % 5);
    }
  }
}

// A re-request gets the whole acquisition burst again, however many tries the first request took.
static void test_hm_re_request_gets_a_fresh_burst() {
  FakeInverter fake(HM_SERIAL);
  const auto f = hm1200_fragments();
  fake.telemetry = [f](int n) { return n == 1 ? std::vector<Bytes>{f[0], f[1], f[3]} : std::vector<Bytes>{f[2]}; };
  HmBench bench(HM_4CH_LAYOUT, {&fake});
  // The request gets through on the 29th try of 30, the re-request on its 3rd.
  g_air.lose = [](const Transmission &) {
    const size_t n = g_air.sent.size();
    return n <= 28 || (n >= 30 && n <= 31);
  };
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 2);
  CHECK_EQ(bench.entities[0].ac_power.states.size(), 1);
}

static void test_hm_incomplete_record_gives_up() {
  FakeInverter fake(HM_SERIAL);
  fake.fragments = hm1200_fragments();
  fake.fragments.pop_back();
  HmBench bench(HM_4CH_LAYOUT, {&fake});
  bench.run_poll();
  CHECK_EQ(fake.telemetry_requests, 5);
  CHECK(bench.entities[0].ac_power.states.empty());
  CHECK(std::string(bench.inverters[0].get_last_error()) == "incomplete response");
}

// On nRF24 neither silence nor a rejection is retried: the request was ACKed.
static void test_hm_power_limit_failures() {
  FakeInverter fake(HM_SERIAL);
  fake.powered = false;
  HmBench bench(HM_4CH_LAYOUT, {&fake}, 60000);
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(g_air.count(OP_POWER_LIMIT), 30);
  fake.powered = true;
  fake.confirms_limits = false;
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  fake.confirms_limits = true;
  fake.limit_status = 1;
  bench.hub.set_power_limit(50, false);
  bench.run(5000);
  CHECK_EQ(fake.limit_requests, 2);
  CHECK((bench.radio_error.states == States{"no ack", "no confirmation", "power-limit rejected"}));
}

static void test_hm_power_limit() {
  FakeInverter fake(HM_SERIAL);
  HmBench bench(HM_4CH_LAYOUT, {&fake}, 60000);
  bench.hub.set_power_limit(70, true);
  bench.run(5000);
  CHECK_EQ(g_air.sent.size(), 1);
  CHECK(g_air.sent[0].data[14] == 0x01 && g_air.sent[0].data[15] == 0x01);  // persistent, HM encoding
  CHECK_EQ(fake.limit_requests, 1);
  CHECK(bench.radio_error.states == States{""});
}

// ------------------------------------------------------------------------------------------------

int main(int argc, char **argv) {
  g_verbose = argc > 1 && strcmp(argv[1], "-v") == 0;
#define RUN(test) \
  do { \
    g_test = #test; \
    if (g_verbose) { \
      std::printf("--- %s\n", #test); \
    } \
    test(); \
  } while (0)
  RUN(test_hms_poll_moves_offline_inverter);
  RUN(test_hms_lost_channel_change_is_repeated);
  RUN(test_hms_restarted_inverter_recovers_in_one_poll);
  RUN(test_hms_power_limit_moves_offline_inverter);
  RUN(test_hms_power_limit_repeats_lost_channel_change);
  RUN(test_hms_silent_inverter_gets_three_tries);
  RUN(test_hms_configured_frequency);
  RUN(test_hms_stuck_channel_change_still_sends_the_request);
  RUN(test_hms_stuck_request_is_a_tx_timeout);
  RUN(test_radio_error_clears_on_accepted_limit);
  RUN(test_rejected_limit_is_not_retried);
  RUN(test_limit_above_100_is_refused);
  RUN(test_repeated_failure_is_logged_once);
  RUN(test_limit_confirmation_from_another_inverter_is_ignored);
  RUN(test_slow_inverters_do_not_starve_the_last_one);
  RUN(test_every_inverter_is_polled_once_per_interval);
  RUN(test_constant_power_limits_do_not_block_polls);
  RUN(test_power_limit_goes_to_the_first_inverter);
  RUN(test_power_limit_of_each_inverter);
  RUN(test_constant_power_limits_do_not_block_another_inverters_limit);
  RUN(test_power_limit_changed_while_one_is_sent);
  RUN(test_power_limit_goes_before_waiting_polls);
  RUN(test_polls_wait_for_the_clock);
  RUN(test_poll_without_time_sends_the_uptime);
  RUN(test_inverter_that_never_answers_goes_offline_once);
  RUN(test_status_follows_the_inverter);
  RUN(test_offline_timeout_survives_the_clock_rollover);
  RUN(test_efficiency);
  RUN(test_missing_inputs_report_unknown);
  RUN(test_every_value_reaches_its_sensor);
  RUN(test_hms_dev_info_is_read_once);
  RUN(test_hm_dev_info_is_read_once);
  RUN(test_only_the_dev_info_with_a_sensor_is_read);
  RUN(test_dev_info_is_not_asked_from_a_silent_inverter);
  RUN(test_missing_dev_info_is_retried_after_the_next_poll);
  RUN(test_unknown_part_number_is_logged);
  RUN(test_dev_info_is_read_on_an_overloaded_hub);
  RUN(test_hms_grid_profile);
  RUN(test_hm_grid_profile);
  RUN(test_grid_profile_sensors);
  RUN(test_unknown_grid_profile);
  RUN(test_alarm_log_is_logged);
  RUN(test_hms_last_alarm);
  RUN(test_hm_last_alarm);
  RUN(test_hms_rf_info);
  RUN(test_hm_rf_info);
  RUN(test_rf_info_is_given_up);
  RUN(test_power_limit_is_read);
  RUN(test_power_limit_number_shows_the_limit_in_use);
  RUN(test_power_limit_number_defaults_to_100);
  RUN(test_power_limit_in_watts);
  RUN(test_rated_power_is_checked);
  RUN(test_power_limit_in_watts_without_rated_power);
  RUN(test_power_limit_from_an_output);
  RUN(test_fragments_in_any_order_and_twice);
  RUN(test_missing_fragment_is_requested_again);
  RUN(test_incomplete_record_gives_up);
  RUN(test_last_fragment_drops_higher_ids);
  RUN(test_id_after_the_last_fragment_is_ignored);
  RUN(test_record_with_bad_crc16_is_collected_afresh);
  RUN(test_silence_after_bad_crc16_is_no_response);
  RUN(test_record_of_another_model_ends_the_poll);
  RUN(test_hms_replies_to_another_dtu_are_ignored);
  RUN(test_hm_poll);
  RUN(test_hm_acquisition_sweeps_the_channels);
  RUN(test_hm_missing_fragment_is_requested_again);
  RUN(test_hm_rx_channel_schedule);
  RUN(test_hm_re_request_gets_a_fresh_burst);
  RUN(test_hm_incomplete_record_gives_up);
  RUN(test_hm_power_limit_failures);
  RUN(test_hm_power_limit);
  if (g_failures == 0) {
    std::printf("OK: all native hub tests passed\n");
    return 0;
  }
  std::printf("%d native hub assertion(s) failed\n", g_failures);
  return 1;
}
