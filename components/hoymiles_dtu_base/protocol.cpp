#include "protocol.h"

#include "esphome/core/hal.h"

#include <cstring>

#ifdef USE_RP2
#include <pico/unique_id.h>
#endif

namespace esphome::hoymiles_dtu {

static uint16_t read_u16_be(const uint8_t *data, size_t offset) {
  return (static_cast<uint16_t>(data[offset]) << 8) | data[offset + 1];
}

static uint32_t read_u32_be(const uint8_t *data, size_t offset) {
  return (static_cast<uint32_t>(data[offset]) << 24) | (static_cast<uint32_t>(data[offset + 1]) << 16) |
         (static_cast<uint32_t>(data[offset + 2]) << 8) | data[offset + 3];
}

static uint32_t read_u32_le(const uint8_t *data, size_t offset) {
  return data[offset] | (static_cast<uint32_t>(data[offset + 1]) << 8) |
         (static_cast<uint32_t>(data[offset + 2]) << 16) | (static_cast<uint32_t>(data[offset + 3]) << 24);
}

static void write_hm_u32_le(uint8_t *data, uint32_t value) {
  data[0] = value & 0xFF;
  data[1] = (value >> 8) & 0xFF;
  data[2] = (value >> 16) & 0xFF;
  data[3] = (value >> 24) & 0xFF;
}

static void write_hm_u32_be(uint8_t *data, uint32_t value) {
  data[0] = (value >> 24) & 0xFF;
  data[1] = (value >> 16) & 0xFF;
  data[2] = (value >> 8) & 0xFF;
  data[3] = value & 0xFF;
}

// The header every DTU request starts with: [0] opcode, [1..4] target inverter id, [5..8] DTU serial.
// On-air byte order must match Ahoy exactly, or the inverter ACKs at the radio layer but rejects the
// request at the app layer (it checks [1..4] against its own id) and routes its reply (to the
// address derived from [5..8]) to somewhere we are not listening. The address bytes are
// `0x01 + idbytes`, so [1..4] = inverter_address[1..4] = LSB-first of (radio_id>>8), and
// [5..8] = dtu_address[1..4] = big-endian dtu_serial. (Ahoy's CP_U32_* macros are misnamed; this
// reproduces their actual output, verified against a live capture: inverter id `82 80 69 89`.)
static void write_request_header(uint8_t *buffer, uint8_t opcode, uint64_t inverter_radio_id, uint32_t dtu_serial) {
  buffer[0] = opcode;
  write_hm_u32_le(&buffer[1], static_cast<uint32_t>(inverter_radio_id >> 8));
  write_hm_u32_be(&buffer[5], dtu_serial);
}

// Append the CRC16 over the control data (from [10]) and the trailing CRC8 to a request of `len`
// bytes. Returns the new length.
static uint8_t append_request_crcs(uint8_t *buffer, uint8_t len) {
  const uint16_t crc16 = hm_crc16(&buffer[10], len - 10);
  buffer[len++] = (crc16 >> 8) & 0xFF;
  buffer[len++] = crc16 & 0xFF;
  buffer[len] = hm_crc8(buffer, len);
  return len + 1;
}

uint8_t hm_crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if ((crc & 0x80) != 0) {
        crc = static_cast<uint8_t>((crc << 1) ^ 0x01);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

uint16_t hm_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if ((crc & 0x0001) != 0) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}

// True when a reply ends in a valid CRC8 over all bytes before it and carries the inverter id of
// `inverter_radio_id` in [1..4] (the request header layout above). `len` must be at least 5.
static bool reply_valid(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id) {
  return hm_crc8(packet, len - 1) == packet[len - 1] &&
         read_u32_le(packet, 1) == static_cast<uint32_t>(inverter_radio_id >> 8);
}

uint64_t hm_radio_id_from_serial(uint64_t serial) {
  return (static_cast<uint64_t>(serial & 0xFF) << 32) | (static_cast<uint64_t>((serial >> 8) & 0xFF) << 24) |
         (static_cast<uint64_t>((serial >> 16) & 0xFF) << 16) | (static_cast<uint64_t>((serial >> 24) & 0xFF) << 8) |
         0x01ULL;
}

void hm_radio_id_to_address(uint64_t radio_id, uint8_t *address) {
  for (uint8_t i = 0; i < 5; i++) {
    address[i] = (radio_id >> (8 * i)) & 0xFF;
  }
}

uint32_t hm_generate_dtu_serial() {
  uint8_t mac[6] = {};
  get_mac_address_raw(mac);
  uint32_t chip_id = (static_cast<uint32_t>(mac[2]) << 24) | (static_cast<uint32_t>(mac[3]) << 16) |
                     (static_cast<uint32_t>(mac[4]) << 8) | mac[5];
#ifdef USE_RP2
  // Without Wi-Fi an RP2 has no MAC yet when the hub is created, and every board would get the same
  // serial. Use the board's unique ID, both halves because either may be equal on two boards.
  static constexpr uint8_t NO_MAC[sizeof(mac)] = {};
  if (memcmp(mac, NO_MAC, sizeof(mac)) == 0) {
    pico_unique_board_id_t board_id;
    pico_get_unique_board_id(&board_id);
    chip_id = read_u32_be(board_id.id, 0) ^ read_u32_be(board_id.id, 4);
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

uint8_t hm_build_realtime_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint32_t timestamp, uint8_t *buffer,
                                  size_t buffer_len) {
  if (buffer_len < 27) {
    return 0;
  }
  memset(buffer, 0, 27);
  write_request_header(buffer, HM_TX_REQ_INFO, inverter_radio_id, dtu_serial);
  buffer[9] = HM_ALL_FRAMES;
  buffer[10] = HM_REAL_TIME_RUN_DATA_DEBUG;
  // Timestamp is transmitted big-endian (MSB first). Confirmed two ways: a live on-air
  // capture of Ahoy (`6A 43 90 09` = a valid epoch) and Ahoy's source, where the
  // misleadingly-named CP_U32_LittleEndian macro actually writes MSB-first (helper.h).
  write_hm_u32_be(&buffer[12], timestamp);
  return append_request_crcs(buffer, 24);
}

uint8_t hm_build_power_limit_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint16_t percent, bool persistent,
                                     bool hms, uint8_t *buffer, size_t buffer_len) {
  if (buffer_len < 19 || percent > 100) {
    return 0;
  }
  memset(buffer, 0, 19);
  write_request_header(buffer, HM_TX_REQ_DEVCONTROL, inverter_radio_id, dtu_serial);
  buffer[9] = HM_SINGLE_FRAME;
  buffer[10] = HM_DEV_CTRL_ACTIVE_POWER;
  buffer[11] = 0x00;
  const uint16_t limit = static_cast<uint16_t>(percent * 10);  // relative %, transmitted ×10
  buffer[12] = (limit >> 8) & 0xFF;
  buffer[13] = limit & 0xFF;
  // RelativPersistent / RelativNonPersistent. The persistent word differs per family: HM uses
  // 0x0101, HMS uses 0x0003 (OpenDTU ActivePowerControlCommand). Both use 0x0001 for non-persistent.
  const uint16_t control = persistent ? (hms ? 0x0003 : 0x0101) : 0x0001;
  buffer[14] = (control >> 8) & 0xFF;
  buffer[15] = control & 0xFF;
  return append_request_crcs(buffer, 16);
}

uint8_t hm_build_channel_change_request(uint64_t inverter_radio_id, uint32_t dtu_serial, HmCmtRegion region,
                                        uint8_t channel, uint8_t *buffer, size_t buffer_len) {
  if (buffer_len < 15) {
    return 0;
  }
  memset(buffer, 0, 15);
  write_request_header(buffer, HM_TX_CHANNEL_CHANGE, inverter_radio_id, dtu_serial);
  // [9..11] identify the band the channel index belongs to: 02 15 21 on the 860 MHz band,
  // 03 17 3C on the 900 MHz band (OpenDTU ChannelChangeCommand::setCountryMode).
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
  // Channel-change commands carry only the app-layer CRC8, no CRC16 over the control data.
  buffer[14] = hm_crc8(buffer, 14);
  return 15;
}

bool hm_packet_addressed_to_dtu(const uint8_t *packet, uint8_t len, uint32_t dtu_serial) {
  return packet != nullptr && len >= 9 && read_u32_be(packet, 5) == dtu_serial;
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
  memset(frame->data.data(), 0, frame->data.size());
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

bool hm_assemble_payload(const HmFrame *frames, uint8_t frame_count, uint8_t *payload, size_t payload_len,
                         uint8_t *assembled_len) {
  if (frames == nullptr || payload == nullptr || assembled_len == nullptr || frame_count == 0) {
    return false;
  }
  uint8_t offset = 0;
  for (uint8_t id = 1; id <= frame_count; id++) {
    const HmFrame *found = nullptr;
    for (uint8_t i = 0; i < frame_count; i++) {
      if (frames[i].id == id) {
        found = &frames[i];
        break;
      }
    }
    if (found == nullptr || found->len == 0) {
      return false;
    }
    if (offset + found->len > payload_len) {
      return false;
    }
    memcpy(&payload[offset], found->data.data(), found->len);
    offset += found->len;
  }
  *assembled_len = offset;
  return true;
}

bool hm_payload_crc_valid(const uint8_t *payload, uint8_t len) {
  if (payload == nullptr || len < 3) {
    return false;
  }
  return hm_crc16(payload, len - 2) == read_u16_be(payload, len - 2);
}

namespace {

// Byte offsets of one DC channel's fields within the assembled realtime record. SHARED_DC_VOLTAGE
// means the input shares the previous channel's voltage reading (Ahoy CALC_UDC_CH: on 4-channel
// inverters the two inputs of an MPPT pair report a single voltage).
constexpr uint8_t SHARED_DC_VOLTAGE = 0xFF;
struct HmChannelLayout {
  uint8_t dc_voltage;
  uint8_t dc_current;
  uint8_t dc_power;
  uint8_t yield_today;
  uint8_t yield_total;
};

// Realtime record layout for a model family. Offsets mirror Ahoy src/hm/hmDefines.h
// hm{1,2,4}chAssignment (verified on-air against an HM-1200). record_len is the number of
// field bytes, without the record's trailing CRC16.
struct HmModelLayout {
  uint8_t channel_count;
  uint8_t record_len;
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

// HMS record layouts. Offsets mirror Ahoy src/hms/hmsDefines.h hms{1,2,4}chAssignment and OpenDTU
// HMS_{1CH,2CH,4CH}.cpp, which agree byte for byte. Note the HMS 1-channel record is laid out
// exactly like the HM 1-channel one (so HMS_1CH_LAYOUT is HM_1CH_LAYOUT), while the HMS 2-/4-channel
// records interleave the DC channels differently than their HM counterparts and, on 4 channels,
// report a separate voltage per input instead of one per MPPT pair.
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
// HMS-450/500 "v2" (serial prefix 1125/1400): one DC input, but a record shaped like the 2-channel
// one with the second channel's fields at zero. Ahoy decodes it with its 2-channel assignment, as here.
// OpenDTU HMS_1CHv2.cpp reads reactive power at 20 and the event code at 18, but both are always zero in
// the records its layout was derived from (OpenDTU issue 1148).
constexpr HmModelLayout HMS_1CH_V2_LAYOUT = {1, 42, 26, 34, 30, 32, 28, 36, 38, 40, {{2, 6, 10, 22, 14}, {}, {}, {}}};

// HERF record layouts (OpenDTU HERF_{1CH,2CH,4CH}.cpp; Ahoy has no HERF support). HERF-600/800 use
// exactly the HMS 2-channel layout and HERF-1600/1800 the HM 4-channel one (OpenDTU's HERF_4CH is a
// subclass of HM_4CH). HERF-300 has its own: the DC field offsets of the HMS-450/500 v2 record, with
// the AC fields of a 2-channel record. OpenDTU marks its reactive power, temperature and event code
// "to be verified", and reads both reactive power and the event code from offset 40.
constexpr HmModelLayout HERF_1CH_LAYOUT = {1, 42, 26, 34, 30, 40, 28, 36, 38, 40, {{2, 6, 10, 22, 14}, {}, {}, {}}};

const HmModelLayout *hm_model_layout(HmModel model) {
  switch (model) {
    case HM_300:
    case HM_350:
    case HM_400:
    // The HMS 1-channel record is identical to the HM 1-channel record.
    case HMS_300:
    case HMS_350:
    case HMS_400:
    case HMS_450:
    case HMS_500:
      return &HM_1CH_LAYOUT;
    case HM_600:
    case HM_700:
    case HM_800:
      return &HM_2CH_LAYOUT;
    case HM_1000:
    case HM_1200:
    case HM_1500:
      return &HM_4CH_LAYOUT;
    case HMS_450_V2:
    case HMS_500_V2:
      return &HMS_1CH_V2_LAYOUT;
    case HMS_600:
    case HMS_700:
    case HMS_800:
    case HMS_900:
    case HMS_1000:
      return &HMS_2CH_LAYOUT;
    case HMS_1600:
    case HMS_1800:
    case HMS_2000:
      return &HMS_4CH_LAYOUT;
    case HERF_300:
      return &HERF_1CH_LAYOUT;
    case HERF_600:
    case HERF_800:
      return &HMS_2CH_LAYOUT;
    case HERF_1600:
    case HERF_1800:
      return &HM_4CH_LAYOUT;
  }
  return nullptr;
}

}  // namespace

bool hm_model_is_hms(HmModel model) {
  switch (model) {
    case HMS_300:
    case HMS_350:
    case HMS_400:
    case HMS_450:
    case HMS_500:
    case HMS_450_V2:
    case HMS_500_V2:
    case HMS_600:
    case HMS_700:
    case HMS_800:
    case HMS_900:
    case HMS_1000:
    case HMS_1600:
    case HMS_1800:
    case HMS_2000:
      return true;
    case HM_300:
    case HM_350:
    case HM_400:
    case HM_600:
    case HM_700:
    case HM_800:
    case HM_1000:
    case HM_1200:
    case HM_1500:
    case HERF_300:
    case HERF_600:
    case HERF_800:
    case HERF_1600:
    case HERF_1800:
      break;
  }
  return false;
}

uint8_t hm_model_channel_count(HmModel model) {
  const HmModelLayout *layout = hm_model_layout(model);
  return layout == nullptr ? 0 : layout->channel_count;
}

bool hm_parse_realtime_payload(HmModel model, const uint8_t *payload, uint8_t len, HmTelemetry *telemetry) {
  // The assembled record is field data starting at byte 0 (it does NOT begin with the 0x0B command
  // byte, which only appears in the request). Per-model offsets come from the layout table above.
  const HmModelLayout *layout = hm_model_layout(model);
  if (payload == nullptr || telemetry == nullptr || layout == nullptr || len < layout->record_len) {
    return false;
  }
  // A longer record belongs to another model and would decode to plausible nonsense. No HERF-300 record
  // has been seen yet, so its exact length is not enforced.
  if (len != layout->record_len && layout != &HERF_1CH_LAYOUT) {
    return false;
  }
  HmTelemetry out;
  float previous_dc_voltage = 0.0f;
  for (uint8_t c = 0; c < layout->channel_count; c++) {
    const HmChannelLayout &ch = layout->channels[c];
    previous_dc_voltage =
        ch.dc_voltage == SHARED_DC_VOLTAGE ? previous_dc_voltage : read_u16_be(payload, ch.dc_voltage) / 10.0f;
    out.channels[c].dc_voltage = previous_dc_voltage;
    out.channels[c].dc_current = read_u16_be(payload, ch.dc_current) / 100.0f;
    out.channels[c].dc_power = read_u16_be(payload, ch.dc_power) / 10.0f;
    out.channels[c].yield_today = read_u16_be(payload, ch.yield_today);
    out.channels[c].yield_total = read_u32_be(payload, ch.yield_total) / 1000.0f;
    out.yield_today += out.channels[c].yield_today;
    out.yield_total += out.channels[c].yield_total;
  }
  out.ac_voltage = read_u16_be(payload, layout->ac_voltage) / 10.0f;
  out.ac_frequency = read_u16_be(payload, layout->ac_frequency) / 100.0f;
  out.ac_power = read_u16_be(payload, layout->ac_power) / 10.0f;
  out.reactive_power = static_cast<int16_t>(read_u16_be(payload, layout->reactive_power)) / 10.0f;
  out.ac_current = read_u16_be(payload, layout->ac_current) / 100.0f;
  out.power_factor = read_u16_be(payload, layout->power_factor) / 1000.0f;
  out.temperature = static_cast<int16_t>(read_u16_be(payload, layout->temperature)) / 10.0f;
  out.event_code = read_u16_be(payload, layout->event_code);
  out.valid = true;
  *telemetry = out;
  return true;
}

const char *hm_model_to_string(HmModel model) {
  switch (model) {
    case HM_300:
      return "HM-300";
    case HM_350:
      return "HM-350";
    case HM_400:
      return "HM-400";
    case HM_600:
      return "HM-600";
    case HM_700:
      return "HM-700";
    case HM_800:
      return "HM-800";
    case HM_1000:
      return "HM-1000";
    case HM_1200:
      return "HM-1200";
    case HM_1500:
      return "HM-1500";
    case HMS_300:
      return "HMS-300";
    case HMS_350:
      return "HMS-350";
    case HMS_400:
      return "HMS-400";
    case HMS_450:
      return "HMS-450";
    case HMS_500:
      return "HMS-500";
    case HMS_450_V2:
      return "HMS-450 v2";
    case HMS_500_V2:
      return "HMS-500 v2";
    case HMS_600:
      return "HMS-600";
    case HMS_700:
      return "HMS-700";
    case HMS_800:
      return "HMS-800";
    case HMS_900:
      return "HMS-900";
    case HMS_1000:
      return "HMS-1000";
    case HMS_1600:
      return "HMS-1600";
    case HMS_1800:
      return "HMS-1800";
    case HMS_2000:
      return "HMS-2000";
    case HERF_300:
      return "HERF-300";
    case HERF_600:
      return "HERF-600";
    case HERF_800:
      return "HERF-800";
    case HERF_1600:
      return "HERF-1600";
    case HERF_1800:
      return "HERF-1800";
  }
  return "unknown";
}

const char *hm_status_to_string(HmStatus status) {
  switch (status) {
    case OFFLINE:
      return "offline";
    case ONLINE:
      return "online";
    case PRODUCING:
      return "producing";
  }
  return "unknown";
}

}  // namespace esphome::hoymiles_dtu
