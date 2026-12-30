#include "protocol.h"

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#include <cstring>

#ifdef USE_RP2
#include <pico/unique_id.h>
#endif

namespace esphome::hoymiles_dtu {

// [0] opcode, [1..4] inverter id, [5..8] DTU serial. A wrong byte order still gets a radio ACK, but
// the inverter ignores the request. Matches Ahoy's actual output (its CP_U32_* macros are
// misnamed), checked against a live capture.
static void write_request_header(uint8_t *buffer, uint8_t opcode, uint64_t inverter_radio_id, uint32_t dtu_serial) {
  buffer[0] = opcode;
  put_le32(&buffer[1], static_cast<uint32_t>(inverter_radio_id >> 8));
  put_be32(&buffer[5], dtu_serial);
}

// CRC16 over the control data from [10], then CRC8 over everything. Returns the new length.
static uint8_t append_request_crcs(uint8_t *buffer, uint8_t len) {
  put_be16(&buffer[len], hm_crc16(&buffer[10], len - 10));
  len += 2;
  buffer[len] = hm_crc8(buffer, len);
  return len + 1;
}

uint8_t hm_crc8(const uint8_t *data, size_t len) { return crc8(data, len, 0x00, 0x01, true); }

uint16_t hm_crc16(const uint8_t *data, size_t len) { return crc16(data, len); }

// `len` must be at least 5.
static bool reply_valid(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id) {
  return hm_crc8(packet, len - 1) == packet[len - 1] &&
         encode_value_le<uint32_t>(&packet[1]) == static_cast<uint32_t>(inverter_radio_id >> 8);
}

uint64_t hm_radio_id_from_serial(uint64_t serial) {
  return (static_cast<uint64_t>(byteswap(static_cast<uint32_t>(serial))) << 8) | 0x01;
}

void hm_radio_id_to_address(uint64_t radio_id, uint8_t *address) {
  for (uint8_t i = 0; i < 5; i++) {
    address[i] = (radio_id >> (8 * i)) & 0xFF;
  }
}

uint32_t hm_generate_dtu_serial() {
  uint8_t mac[6] = {};
  get_mac_address_raw(mac);
  uint32_t chip_id = encode_value<uint32_t>(&mac[2]);
#ifdef USE_RP2
  // Without Wi-Fi an RP2 has no MAC yet; use the unique board ID (both halves, either may repeat).
  static constexpr uint8_t NO_MAC[sizeof(mac)] = {};
  if (memcmp(mac, NO_MAC, sizeof(mac)) == 0) {
    pico_unique_board_id_t board_id;
    pico_get_unique_board_id(&board_id);
    chip_id = encode_value<uint32_t>(&board_id.id[0]) ^ encode_value<uint32_t>(&board_id.id[4]);
  }
#endif
  uint32_t dtu_serial = 0x80000000UL;
  for (uint8_t i = 0; i < 28; i += 4) {
    uint8_t nibble = (chip_id >> i) & 0x0F;
    if (nibble > 9) {
      nibble -= 6;
    }
    dtu_serial |= static_cast<uint32_t>(nibble) << i;
  }
  return dtu_serial;
}

HmPacket hm_build_info_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint8_t data_type, uint32_t timestamp) {
  HmPacket packet;
  uint8_t *buffer = packet.data.data();
  write_request_header(buffer, HM_TX_REQ_INFO, inverter_radio_id, dtu_serial);
  buffer[9] = HM_ALL_FRAMES;
  buffer[10] = data_type;
  // Big-endian, despite Ahoy's CP_U32_LittleEndian macro name (confirmed on air).
  put_be32(&buffer[12], timestamp);
  packet.len = append_request_crcs(buffer, 24);
  return packet;
}

HmPacket hm_build_power_limit_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint16_t percent,
                                      bool persistent, bool hms) {
  HmPacket packet;
  if (percent > 100) {
    return packet;
  }
  uint8_t *buffer = packet.data.data();
  write_request_header(buffer, HM_TX_REQ_DEVCONTROL, inverter_radio_id, dtu_serial);
  buffer[9] = HM_SINGLE_FRAME;
  buffer[10] = HM_DEV_CTRL_ACTIVE_POWER;
  put_be16(&buffer[12], percent * 10);
  // Persistent word per OpenDTU; Ahoy sends the HM one to HMS too, which OpenDTU calls a bug.
  put_be16(&buffer[14], persistent ? (hms ? 0x0003 : 0x0101) : 0x0001);
  packet.len = append_request_crcs(buffer, 16);
  return packet;
}

HmPacket hm_build_channel_change_request(uint64_t inverter_radio_id, uint32_t dtu_serial, HmCmtRegion region,
                                         uint8_t channel) {
  HmPacket packet;
  uint8_t *buffer = packet.data.data();
  write_request_header(buffer, HM_TX_CHANNEL_CHANGE, inverter_radio_id, dtu_serial);
  // Band of the channel index (OpenDTU ChannelChangeCommand::setCountryMode).
  if (region == HM_REGION_EU) {
    buffer[9] = 0x02;
    buffer[10] = 0x15;
    buffer[11] = 0x21;
  } else {
    buffer[9] = 0x03;
    buffer[10] = 0x17;
    buffer[11] = 0x3C;
  }
  buffer[12] = channel;
  buffer[13] = 0x14;
  // No CRC16 on this command.
  buffer[14] = hm_crc8(buffer, 14);
  packet.len = 15;
  return packet;
}

bool hm_packet_addressed_to_dtu(const uint8_t *packet, uint8_t len, uint32_t dtu_serial) {
  return packet != nullptr && len >= 9 && encode_value<uint32_t>(&packet[5]) == dtu_serial;
}

bool hm_parse_frame(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, HmFrame *frame) {
  if (packet == nullptr || frame == nullptr || len < 12 || len > HM_MAX_PACKET_SIZE) {
    return false;
  }
  if (packet[0] != (HM_TX_REQ_INFO | HM_ALL_FRAMES) || !reply_valid(packet, len, inverter_radio_id)) {
    return false;
  }
  const uint8_t frame_id = packet[9] & 0x7F;
  if (frame_id == 0 || frame_id > HM_MAX_FRAME_COUNT) {
    return false;
  }
  frame->id = frame_id;
  frame->len = len - 11;
  frame->last = (packet[9] & 0x80) != 0;
  memcpy(frame->data.data(), &packet[10], frame->len);
  return true;
}

bool hm_parse_dev_control_response(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, bool *accepted) {
  if (packet == nullptr || accepted == nullptr || len < 15 || len > HM_MAX_PACKET_SIZE) {
    return false;
  }
  if (packet[0] != (HM_TX_REQ_DEVCONTROL | HM_ALL_FRAMES) || packet[12] != HM_DEV_CTRL_ACTIVE_POWER ||
      !reply_valid(packet, len, inverter_radio_id)) {
    return false;
  }
  *accepted = packet[10] == 0x00 && packet[11] == 0x00 && packet[13] == 0x00;
  return true;
}

void HmFrameAssembler::reset() {
  for (HmFrame &frame : this->frames_) {
    frame.len = 0;
  }
  this->received_ = 0;
  this->expected_ = HM_MAX_FRAME_COUNT;
}

HmFrameAssembler::AddResult HmFrameAssembler::add(const HmFrame &frame) {
  if (frame.id == 0 || frame.id > this->expected_ || frame.len == 0) {
    return AddResult::ADD_RESULT_REJECTED;
  }
  HmFrame &slot = this->frames_[frame.id - 1];
  const bool duplicate = slot.len != 0;
  slot = frame;
  if (duplicate) {
    return AddResult::ADD_RESULT_DUPLICATE;
  }
  this->received_++;
  if (frame.last) {
    // Frames past the last one belong to another reply.
    for (uint8_t i = frame.id; i < this->expected_; i++) {
      if (this->frames_[i].len != 0) {
        this->frames_[i].len = 0;
        this->received_--;
      }
    }
    this->expected_ = frame.id;
  }
  return AddResult::ADD_RESULT_ACCEPTED;
}

bool HmFrameAssembler::assemble(uint8_t *payload, size_t payload_len, uint8_t *assembled_len) const {
  if (!this->complete()) {
    return false;
  }
  size_t offset = 0;
  for (uint8_t i = 0; i < this->expected_; i++) {
    const HmFrame &frame = this->frames_[i];
    if (offset + frame.len > payload_len) {
      return false;
    }
    memcpy(&payload[offset], frame.data.data(), frame.len);
    offset += frame.len;
  }
  *assembled_len = offset;
  return true;
}

bool hm_payload_crc_valid(const uint8_t *payload, uint8_t len) {
  if (payload == nullptr || len < 3) {
    return false;
  }
  return hm_crc16(payload, len - 2) == encode_value<uint16_t>(&payload[len - 2]);
}

constexpr HmModelLayout HM_1CH_LAYOUT = {1, 30, 14, 22, 18, 20, 16, 24, 26, 28, {{2, 4, 6, 12, 8}, {}, {}, {}}};
constexpr HmModelLayout HM_2CH_LAYOUT = {
    2, 42, 26, 34, 30, 32, 28, 36, 38, 40, {{2, 4, 6, 22, 14}, {8, 10, 12, 24, 18}, {}, {}}};
constexpr HmModelLayout HM_4CH_LAYOUT = {
    4,
    62,
    46,
    54,
    50,
    52,
    48,
    56,
    58,
    60,
    {{2, 4, 8, 20, 12}, {SHARED_DC_VOLTAGE, 6, 10, 22, 16}, {24, 26, 30, 42, 34}, {SHARED_DC_VOLTAGE, 28, 32, 44, 38}}};
constexpr HmModelLayout HMS_1CH_LAYOUT = HM_1CH_LAYOUT;
constexpr HmModelLayout HMS_2CH_LAYOUT = {
    2, 42, 26, 34, 30, 32, 28, 36, 38, 40, {{2, 6, 10, 22, 14}, {4, 8, 12, 24, 18}, {}, {}}};
constexpr HmModelLayout HMS_4CH_LAYOUT = {
    4,
    66,
    50,
    58,
    54,
    56,
    52,
    60,
    62,
    64,
    {{2, 6, 10, 22, 14}, {4, 8, 12, 24, 18}, {26, 30, 34, 46, 38}, {28, 32, 36, 48, 42}}};
constexpr HmModelLayout HMS_V2_1CH_LAYOUT = {1, 42, 26, 34, 30, 32, 28, 36, 38, 40, {{2, 6, 10, 22, 14}, {}, {}, {}}};
constexpr HmModelLayout HERF_1CH_LAYOUT = {1, 42, 26, 34, 30, 40, 28, 36, 38, 40, {{2, 6, 10, 22, 14}, {}, {}, {}}};
constexpr HmModelLayout HERF_2CH_LAYOUT = HMS_2CH_LAYOUT;
constexpr HmModelLayout HERF_4CH_LAYOUT = HM_4CH_LAYOUT;

bool hm_parse_realtime_payload(const HmModelLayout &layout, const uint8_t *payload, uint8_t len,
                               HmTelemetry *telemetry) {
  if (payload == nullptr || telemetry == nullptr || len < layout.record_len) {
    return false;
  }
  // Another model's record would decode to plausible nonsense. HERF-300 length is unconfirmed.
  if (len != layout.record_len && &layout != &HERF_1CH_LAYOUT) {
    return false;
  }
  HmTelemetry out;
  float previous_dc_voltage = 0.0f;
  for (uint8_t c = 0; c < layout.channel_count; c++) {
    const HmChannelLayout &ch = layout.channels[c];
    previous_dc_voltage = ch.dc_voltage == SHARED_DC_VOLTAGE ? previous_dc_voltage
                                                             : encode_value<uint16_t>(&payload[ch.dc_voltage]) / 10.0f;
    out.channels[c].dc_voltage = previous_dc_voltage;
    out.channels[c].dc_current = encode_value<uint16_t>(&payload[ch.dc_current]) / 100.0f;
    out.channels[c].dc_power = encode_value<uint16_t>(&payload[ch.dc_power]) / 10.0f;
    out.channels[c].yield_today = encode_value<uint16_t>(&payload[ch.yield_today]);
    out.channels[c].yield_total = encode_value<uint32_t>(&payload[ch.yield_total]) / 1000.0f;
    out.yield_today += out.channels[c].yield_today;
    out.yield_total += out.channels[c].yield_total;
  }
  out.ac_voltage = encode_value<uint16_t>(&payload[layout.ac_voltage]) / 10.0f;
  out.ac_frequency = encode_value<uint16_t>(&payload[layout.ac_frequency]) / 100.0f;
  out.ac_power = encode_value<uint16_t>(&payload[layout.ac_power]) / 10.0f;
  out.reactive_power = encode_value<int16_t>(&payload[layout.reactive_power]) / 10.0f;
  out.ac_current = encode_value<uint16_t>(&payload[layout.ac_current]) / 100.0f;
  out.power_factor = encode_value<uint16_t>(&payload[layout.power_factor]) / 1000.0f;
  out.temperature = encode_value<int16_t>(&payload[layout.temperature]) / 10.0f;
  out.event_code = encode_value<uint16_t>(&payload[layout.event_code]);
  *telemetry = out;
  return true;
}

// OpenDTU documents 14 bytes and takes up to 20. Realtime records start at 30.
static constexpr uint8_t DEV_INFO_MIN_LEN = 14;
static constexpr uint8_t DEV_INFO_MAX_LEN = 20;
// Sent instead of the real one while the inverter starts (OpenDTU DevInfoParser::containsValidData).
static constexpr uint32_t PLACEHOLDER_PART_NUMBER = 124097;

static bool dev_info_len_valid(const uint8_t *payload, uint8_t len) {
  return payload != nullptr && len >= DEV_INFO_MIN_LEN && len <= DEV_INFO_MAX_LEN;
}

bool hm_parse_firmware_info(const uint8_t *payload, uint8_t len, HmFirmwareInfo *info) {
  if (info == nullptr || !dev_info_len_valid(payload, len)) {
    return false;
  }
  // Decimal digits: 1025 is October 25, 1837 is 18:37.
  const uint16_t year = encode_value<uint16_t>(&payload[2]);
  const uint16_t month_day = encode_value<uint16_t>(&payload[4]);
  const uint16_t hour_minute = encode_value<uint16_t>(&payload[6]);
  const uint16_t month = month_day / 100;
  const uint16_t day = month_day % 100;
  const uint16_t hour = hour_minute / 100;
  const uint16_t minute = hour_minute % 100;
  if (year <= 2016 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || minute > 59) {
    return false;
  }
  info->version = encode_value<uint16_t>(&payload[0]);
  info->bootloader_version = encode_value<uint16_t>(&payload[8]);
  info->build_year = year;
  info->build_month = month;
  info->build_day = day;
  info->build_hour = hour;
  info->build_minute = minute;
  return true;
}

bool hm_parse_hardware_info(const uint8_t *payload, uint8_t len, HmHardwareInfo *info) {
  if (info == nullptr || !dev_info_len_valid(payload, len)) {
    return false;
  }
  const uint32_t part_number = encode_value<uint32_t>(&payload[2]);
  if (part_number == 0 || part_number == PLACEHOLDER_PART_NUMBER) {
    return false;
  }
  info->part_number = part_number;
  info->version_major = payload[6];
  info->version_minor = payload[7];
  return true;
}

struct HardwareModel {
  uint32_t part;  // first three bytes of the part number
  char name[HM_HARDWARE_MODEL_SIZE];
};

// From OpenDTU's DevInfoParser.cpp, without the HMT models.
static const HardwareModel HARDWARE_MODELS[] PROGMEM = {
    {0x101010, "HM-300-1T"},   {0x101020, "HM-350-1T"},       {0x101030, "HM-400-1T"},   {0x101040, "HM-400-1T"},
    {0x101110, "HM-600-2T"},   {0x101120, "HM-700-2T"},       {0x101130, "HM-800-2T"},   {0x101140, "HM-800-2T"},
    {0x101210, "HM-1200-4T"},  {0x100230, "MI-1500-4T Gen3"}, {0x101230, "HM-1500-4T"},  {0x102011, "HMS-300-1T"},
    {0x102021, "HMS-350-1T"},  {0x102041, "HMS-400-1T"},      {0x101051, "HMS-450-1T"},  {0x102051, "HMS-450-1T"},
    {0x101071, "HMS-500-1T"},  {0x102071, "HMS-500-1T v2"},   {0x102111, "HMS-600-2T"},  {0x102121, "HMS-700-2T"},
    {0x102141, "HMS-800-2T"},  {0x101141, "HMS-800-2T-LV"},   {0x101151, "HMS-900-2T"},  {0x102151, "HMS-900-2T"},
    {0x102171, "HMS-1000-2T"}, {0x101171, "HMS-1000-2T"},     {0x102241, "HMS-1600-4T"}, {0x101251, "HMS-1800-4T"},
    {0x102251, "HMS-1800-4T"}, {0x101271, "HMS-2000-4T"},     {0x102271, "HMS-2000-4T"}, {0xF10110, "HERF-600"},
    {0xF10114, "HERF-800"},    {0xF10124, "HERF-1600"},       {0xF10122, "HERF-1800"},
};

bool hm_hardware_model(uint32_t part_number, char (&model)[HM_HARDWARE_MODEL_SIZE]) {
  for (const HardwareModel &entry : HARDWARE_MODELS) {
    HardwareModel candidate;
    progmem_memcpy(&candidate, &entry, sizeof(candidate));
    if (candidate.part == part_number >> 8) {
      memcpy(model, candidate.name, sizeof(candidate.name));
      return true;
    }
  }
  return false;
}

struct GridProfileName {
  uint16_t id;
  char name[HM_GRID_PROFILE_NAME_SIZE];
};

// The ids are from OpenDTU's GridProfileParser.cpp, the names are those of the standards.
static const GridProfileName GRID_PROFILE_NAMES[] PROGMEM = {
    {0x0200, "US - IEEE 1547 240V"},       {0x0300, "DE - VDE-AR-N 4105:2018"}, {0x0301, "DE - VDE-AR-N 4105:2011"},
    {0x0a00, "EU - EN 50549-1:2019"},      {0x0c00, "AT - TOR Erzeuger"},       {0x0d04, "FR - NF EN 50549-1:2019"},
    {0x1000, "ES - RD 1699/2011"},         {0x1200, "PL - EN 50438"},           {0x2900, "NL - NEN-EN 50549-1:2019"},
    {0x3700, "CH - NA/EEA-NE7 - CH 2020"},
};

bool hm_grid_profile_valid(const uint8_t *record, uint8_t len) {
  return len > 6 && encode_value<uint32_t>(record) != 0;
}

bool hm_grid_profile_name(const uint8_t *record, char (&name)[HM_GRID_PROFILE_NAME_SIZE]) {
  const uint16_t id = encode_value<uint16_t>(record);
  for (const GridProfileName &entry : GRID_PROFILE_NAMES) {
    GridProfileName candidate;
    progmem_memcpy(&candidate, &entry, sizeof(candidate));
    if (candidate.id == id) {
      memcpy(name, candidate.name, sizeof(candidate.name));
      return true;
    }
  }
  return false;
}

void hm_grid_profile_version(const uint8_t *record, char (&version)[HM_GRID_PROFILE_VERSION_SIZE]) {
  buf_append_printf(version, sizeof(version), 0, "%u.%u.%u", record[2] >> 4, record[2] & 0x0F, record[3]);
}

}  // namespace esphome::hoymiles_dtu
