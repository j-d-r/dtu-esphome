#pragma once

#include "esphome/core/defines.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <ctime>

namespace esphome::hoymiles_dtu {

static constexpr uint8_t HM_MAX_CHANNELS = 4;
// The longest record is the alarm log: 15 entries, 184 bytes with the CRC16, twelve fragments of 16.
static constexpr uint8_t HM_MAX_FRAME_COUNT = 12;
static constexpr uint8_t HM_MAX_PAYLOAD_SIZE = 192;
static constexpr uint8_t HM_MAX_PACKET_SIZE = 32;
// A packet minus its 10-byte header and CRC8.
static constexpr uint8_t HM_MAX_FRAME_DATA = HM_MAX_PACKET_SIZE - 11;
static constexpr uint8_t HM_RF_CHANNELS[5] = {3, 23, 40, 61, 75};

static constexpr uint8_t HM_TX_REQ_RF_INFO = 0x06;
static constexpr uint8_t HM_TX_REQ_INFO = 0x15;
static constexpr uint8_t HM_TX_REQ_DEVCONTROL = 0x51;
static constexpr uint8_t HM_ALL_FRAMES = 0x80;
static constexpr uint8_t HM_SINGLE_FRAME = 0x81;
// Data types of an HM_TX_REQ_INFO request.
static constexpr uint8_t HM_DEV_INFO_SIMPLE = 0x00;  // hardware
static constexpr uint8_t HM_DEV_INFO_ALL = 0x01;     // firmware
static constexpr uint8_t HM_GRID_PROFILE = 0x02;
static constexpr uint8_t HM_SYSTEM_CONFIG = 0x05;  // power limit
static constexpr uint8_t HM_REAL_TIME_RUN_DATA_DEBUG = 0x0B;
static constexpr uint8_t HM_ALARM_LOG = 0x11;
// Not a data type: stands for an HM_TX_REQ_RF_INFO request, which has none.
static constexpr uint8_t HM_RF_INFO = 0xFF;
static constexpr uint8_t HM_DEV_CTRL_ACTIVE_POWER = 0x0B;
static constexpr uint8_t HM_TX_CHANNEL_CHANGE = 0x56;

// Channel indexes count up from the base frequency. An HMS inverter listens on its boot frequency
// after power-up (or ~15 min without a DTU) until told to switch.
enum HmCmtRegion : uint8_t {
  HM_REGION_EU,      // base 860 MHz, legal 863-870, work default 865, inverter boot 868
  HM_REGION_US,      // base 900 MHz, legal 905-925, work default 918, inverter boot 915
  HM_REGION_BRAZIL,  // base 900 MHz, legal 915-928, work default 918, inverter boot 915
};

static constexpr uint32_t HM_CMT_CHANNEL_STEP_HZ = 250000;

// The input shares the previous input's voltage.
static constexpr uint8_t SHARED_DC_VOLTAGE = 0xFF;

struct HmChannelLayout {
  uint8_t dc_voltage;
  uint8_t dc_current;
  uint8_t dc_power;
  uint8_t yield_today;
  uint8_t yield_total;
};

struct HmModelLayout {
  uint8_t channel_count;
  uint8_t record_len;  // without the CRC16
  uint8_t ac_voltage;
  uint8_t ac_current;
  uint8_t ac_power;
  uint8_t reactive_power;
  uint8_t ac_frequency;
  uint8_t power_factor;
  uint8_t temperature;
  uint8_t event_code;
  HmChannelLayout channels[HM_MAX_CHANNELS];
};

// One per family; FAMILIES in __init__.py says which inverters belong to each.
extern const HmModelLayout HM_1CH_LAYOUT;
extern const HmModelLayout HM_2CH_LAYOUT;
extern const HmModelLayout HM_4CH_LAYOUT;
extern const HmModelLayout HMS_1CH_LAYOUT;
extern const HmModelLayout HMS_V2_1CH_LAYOUT;
extern const HmModelLayout HMS_2CH_LAYOUT;
extern const HmModelLayout HMS_4CH_LAYOUT;
extern const HmModelLayout HERF_1CH_LAYOUT;
extern const HmModelLayout HERF_2CH_LAYOUT;
extern const HmModelLayout HERF_4CH_LAYOUT;

struct HmChannelData {
  float dc_voltage{0.0f};
  float dc_current{0.0f};
  float dc_power{0.0f};
  float yield_today{0.0f};
  float yield_total{0.0f};
};

struct HmTelemetry {
  float ac_voltage{0.0f};
  float ac_current{0.0f};
  float ac_power{0.0f};
  float dc_power{0.0f};  // of all inputs
  float ac_frequency{0.0f};
  float reactive_power{0.0f};
  float power_factor{0.0f};
  float temperature{0.0f};
  float yield_today{0.0f};
  float yield_total{0.0f};
  uint16_t event_code{0};
  std::array<HmChannelData, HM_MAX_CHANNELS> channels{};
};

// Version numbers read as major * 10000 + minor * 100 + patch.
struct HmFirmwareInfo {
  uint16_t version{0};
  uint16_t bootloader_version{0};
  uint16_t build_year{0};
  uint8_t build_month{0};
  uint8_t build_day{0};
  uint8_t build_hour{0};
  uint8_t build_minute{0};
};

// An entry of the inverter's event log. The times are in seconds since midnight UTC.
struct HmAlarm {
  uint16_t id{0};      // 0 for an empty entry
  uint16_t number{0};  // counts up
  uint32_t start{0};
  uint32_t end{0};
  bool ended{false};
};

struct HmHardwareInfo {
  uint32_t part_number{0};
  uint8_t version_major{0};
  uint8_t version_minor{0};
};

// Versions of the inverter's radio module.
struct HmRfInfo {
  std::array<uint8_t, 4> hardware_version{};
  std::array<uint8_t, 4> firmware_version{};
};

static constexpr size_t HM_HARDWARE_MODEL_SIZE = 16;  // these sizes include the terminator
static constexpr size_t HM_GRID_PROFILE_NAME_SIZE = 26;
static constexpr size_t HM_GRID_PROFILE_VERSION_SIZE = sizeof("15.15.255");
static constexpr size_t HM_ALARM_TEXT_SIZE = 72;

struct HmPacket {
  std::array<uint8_t, HM_MAX_PACKET_SIZE> data{};
  uint8_t len{0};  // 0: the request could not be built
};

struct HmFrame {
  uint8_t id{0};
  uint8_t len{0};
  bool last{false};
  std::array<uint8_t, HM_MAX_FRAME_DATA> data{};
};

// Puts one reply back together from its frames, which may arrive in any order and more than once.
class HmFrameAssembler final {
 public:
  enum class AddResult : uint8_t {
    ADD_RESULT_ACCEPTED,
    ADD_RESULT_DUPLICATE,  // replaces the frame with the same id
    ADD_RESULT_REJECTED,   // id past the last frame
  };

  void reset();
  AddResult add(const HmFrame &frame);
  // Frames held, out of expected().
  uint8_t received() const { return this->received_; }
  // HM_MAX_FRAME_COUNT until the last frame arrives, then its id.
  uint8_t expected() const { return this->expected_; }
  bool complete() const { return this->received_ == this->expected_; }
  // Concatenates the frames of a complete reply. False if it is incomplete or too long for `payload`.
  bool assemble(uint8_t *payload, size_t payload_len, uint8_t *assembled_len) const;

 protected:
  std::array<HmFrame, HM_MAX_FRAME_COUNT> frames_{};  // by id - 1; len 0 is a missing frame
  uint8_t received_{0};
  uint8_t expected_{HM_MAX_FRAME_COUNT};
};

// An unset clock counts up from 1970.
inline bool hm_clock_is_set(std::time_t epoch) { return epoch > 1600000000; }

uint8_t hm_crc8(const uint8_t *data, size_t len);
uint16_t hm_crc16(const uint8_t *data, size_t len);
uint64_t hm_radio_id_from_serial(uint64_t serial);
void hm_radio_id_to_address(uint64_t radio_id, uint8_t *address);
uint32_t hm_generate_dtu_serial();
// `data_type`: one of the HM_TX_REQ_INFO data types above.
HmPacket hm_build_info_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint8_t data_type, uint32_t timestamp);
HmPacket hm_build_rf_info_request(uint64_t inverter_radio_id, uint32_t dtu_serial);
struct HmPowerLimit {
  uint16_t tenths{1000};  // of a percent of the rated power, or of a watt
  bool watts{false};
  bool persistent{false};  // survives an inverter restart
};
// An empty packet if the limit is above 100%. `hms`: these inverters encode the limit type differently.
HmPacket hm_build_power_limit_request(uint64_t inverter_radio_id, uint32_t dtu_serial, const HmPowerLimit &limit,
                                      bool hms);

// HMS/HMT: move to CMT2300A channel `channel`. Sent on the boot frequency, never answered.
HmPacket hm_build_channel_change_request(uint64_t inverter_radio_id, uint32_t dtu_serial, HmCmtRegion region,
                                         uint8_t channel);

// The CMT2300A has no hardware address filter, so foreign traffic is dropped with this.
bool hm_packet_addressed_to_dtu(const uint8_t *packet, uint8_t len, uint32_t dtu_serial);
bool hm_parse_frame(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, HmFrame *frame);
bool hm_parse_dev_control_response(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, bool *accepted);
// The reply to an HM_TX_REQ_RF_INFO request is this one packet, without a CRC16.
bool hm_parse_rf_info(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, HmRfInfo *info);
// Catches a record stitched from the wrong fragments, which the per-fragment CRC8 cannot.
bool hm_payload_crc_valid(const uint8_t *payload, uint8_t len);
// `len` excludes the trailing CRC16.
bool hm_parse_realtime_payload(const HmModelLayout &layout, const uint8_t *payload, uint8_t len,
                               HmTelemetry *telemetry);
// Replies to HM_DEV_INFO_ALL and HM_DEV_INFO_SIMPLE. False for another record, or for the placeholder
// values an inverter sends while it does not know them yet.
bool hm_parse_firmware_info(const uint8_t *payload, uint8_t len, HmFirmwareInfo *info);
bool hm_parse_hardware_info(const uint8_t *payload, uint8_t len, HmHardwareInfo *info);
// Reply to HM_SYSTEM_CONFIG. False for another record.
bool hm_parse_power_limit(const uint8_t *payload, uint8_t len, float *percent);
// Copies the model name of a part number to `model`. False if the part number is not known.
bool hm_hardware_model(uint32_t part_number, char (&model)[HM_HARDWARE_MODEL_SIZE]);
// Rated AC power in W. 0 if the part number is not known.
uint16_t hm_rated_power(uint32_t part_number);
// `len` excludes the CRC16. False for a record without any section or without a profile.
bool hm_grid_profile_valid(const uint8_t *record, uint8_t len);
// The next two take a valid record. False if the profile is not known.
bool hm_grid_profile_name(const uint8_t *record, char (&name)[HM_GRID_PROFILE_NAME_SIZE]);
void hm_grid_profile_version(const uint8_t *record, char (&version)[HM_GRID_PROFILE_VERSION_SIZE]);
#ifdef USE_HOYMILES_LAST_ALARM
// Reads entry `index`, from 0, of an HM_ALARM_LOG reply. False after the last one. `len` excludes the CRC16.
bool hm_parse_alarm(const uint8_t *record, uint8_t len, uint8_t index, HmAlarm *alarm);
// Id of the newest alarm in an HM_ALARM_LOG reply, 0 if there is none. Inverter starts and time
// calibrations do not count. `len` excludes the CRC16. False for a record that is too short.
bool hm_parse_last_alarm(const uint8_t *record, uint8_t len, uint16_t *id);
// "Unknown alarm <id>" if the id is not known.
void hm_alarm_text(uint16_t id, char (&text)[HM_ALARM_TEXT_SIZE]);
#endif

}  // namespace esphome::hoymiles_dtu
