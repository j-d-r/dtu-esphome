#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome::hoymiles_dtu {

static constexpr uint8_t HM_MAX_CHANNELS = 4;
static constexpr uint8_t HM_MAX_FRAME_COUNT = 8;
static constexpr uint8_t HM_MAX_PAYLOAD_SIZE = 96;
/// Largest single RF packet handed to ingest_packet_ (NRF24 and CMT2300A both cap at 32 bytes).
static constexpr uint8_t HM_MAX_PACKET_SIZE = 32;
/// Record bytes one fragment can carry: a packet minus its 10-byte header and trailing CRC8.
static constexpr uint8_t HM_MAX_FRAME_DATA = HM_MAX_PACKET_SIZE - 11;
static constexpr uint8_t HM_RF_CHANNELS[5] = {3, 23, 40, 61, 75};

static constexpr uint8_t HM_TX_REQ_INFO = 0x15;
static constexpr uint8_t HM_TX_REQ_DEVCONTROL = 0x51;
static constexpr uint8_t HM_ALL_FRAMES = 0x80;
static constexpr uint8_t HM_SINGLE_FRAME = 0x81;
static constexpr uint8_t HM_REAL_TIME_RUN_DATA_DEBUG = 0x0B;
static constexpr uint8_t HM_DEV_CTRL_ACTIVE_POWER = 0x0B;  // ActivePowerContr (=11)
// HMS/HMT only: tell the inverter which CMT2300A frequency channel to use from now on. Sent on the
// inverter's boot frequency; it never answers (see hm_build_channel_change_request).
static constexpr uint8_t HM_TX_CHANNEL_CHANGE = 0x56;

// Sub-GHz band/region of a CMT2300A radio. The base frequency is the register-bank frequency the
// channel index counts up from in HM_CMT_CHANNEL_STEP_HZ steps; the boot frequency is where an HMS
// inverter listens after power-up (or after ~15 min without a DTU) until it is told to switch.
enum HmCmtRegion : uint8_t {
  HM_REGION_EU,      // base 860 MHz, legal 863-870, work default 865, inverter boot 868
  HM_REGION_US,      // base 900 MHz, legal 905-925, work default 918, inverter boot 915
  HM_REGION_BRAZIL,  // base 900 MHz, legal 915-928, work default 918, inverter boot 915
};

static constexpr uint32_t HM_CMT_CHANNEL_STEP_HZ = 250000;

// As dc_voltage: the input shares the previous input's voltage.
static constexpr uint8_t SHARED_DC_VOLTAGE = 0xFF;

struct HmChannelLayout {
  uint8_t dc_voltage;
  uint8_t dc_current;
  uint8_t dc_power;
  uint8_t yield_today;
  uint8_t yield_total;
};

// Offsets of the fields in a realtime record.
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

enum HmStatus : uint8_t {
  OFFLINE,
  ONLINE,
  PRODUCING,
};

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
  float ac_frequency{0.0f};
  float reactive_power{0.0f};
  float power_factor{0.0f};
  float temperature{0.0f};
  float yield_today{0.0f};
  float yield_total{0.0f};
  uint16_t event_code{0};
  std::array<HmChannelData, HM_MAX_CHANNELS> channels{};
};

struct HmFrame {
  uint8_t id{0};
  uint8_t len{0};
  std::array<uint8_t, HM_MAX_FRAME_DATA> data{};
};

uint8_t hm_crc8(const uint8_t *data, size_t len);
uint16_t hm_crc16(const uint8_t *data, size_t len);
uint64_t hm_radio_id_from_serial(uint64_t serial);
void hm_radio_id_to_address(uint64_t radio_id, uint8_t *address);
uint32_t hm_generate_dtu_serial();
uint8_t hm_build_realtime_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint32_t timestamp, uint8_t *buffer,
                                  size_t buffer_len);
// Active-power-limit DevControl request. percent is 0..100; persistent=true survives an inverter
// restart (RelativPersistent), false is RelativNonPersistent. hms selects the control-word encoding:
// HM uses 0x0101/0x0001, HMS uses 0x0003/0x0001 (OpenDTU ActivePowerControlCommand
// _powerLimitControlTypeValues; Ahoy sends the HM words to HMS inverters too, which OpenDTU treats as
// a bug). Returns packet length or 0 on error.
uint8_t hm_build_power_limit_request(uint64_t inverter_radio_id, uint32_t dtu_serial, uint16_t percent, bool persistent,
                                     bool hms, uint8_t *buffer, size_t buffer_len);

// HMS/HMT channel-change request (opcode 0x56): tells the inverter to move to CMT2300A frequency
// channel `channel`. Transmitted on the inverter's boot frequency, carries only the app-layer CRC8
// (no CRC16), and is never answered. Layout per OpenDTU ChannelChangeCommand:
// [9..11] are region-specific magic bytes, [12] the channel, [13]=0x14. Returns the length (15) or 0.
uint8_t hm_build_channel_change_request(uint64_t inverter_radio_id, uint32_t dtu_serial, HmCmtRegion region,
                                        uint8_t channel, uint8_t *buffer, size_t buffer_len);

// True when a received packet carries our DTU serial in its [5..8] router-address field. The
// CMT2300A has no hardware address filter (unlike the nRF24's pipes), so a CMT receiver must drop
// foreign traffic in software before treating it as a reply to our own request.
bool hm_packet_addressed_to_dtu(const uint8_t *packet, uint8_t len, uint32_t dtu_serial);
bool hm_parse_frame(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, HmFrame *frame);
// True when `packet` is a CRC8-valid DevControl reply (0xD1) from this inverter to an active-power
// command; `accepted` then says whether the inverter took it (Ahoy parseDevCtrl: [10], [11] and
// [13] all zero). Ahoy and OpenDTU check the inverter id (and OpenDTU the CRC8) on every reply.
bool hm_parse_dev_control_response(const uint8_t *packet, uint8_t len, uint64_t inverter_radio_id, bool *accepted);
bool hm_assemble_payload(const HmFrame *frames, uint8_t frame_count, uint8_t *payload, size_t payload_len,
                         uint8_t *assembled_len);
// True when an assembled record ends in a valid CRC16 (big-endian) over all the bytes before it.
// The per-fragment CRC8 cannot catch a record stitched together from the wrong fragments; this can
// (Ahoy compilePayload checks the same).
bool hm_payload_crc_valid(const uint8_t *payload, uint8_t len);
// Decode an assembled realtime record into telemetry. `len` excludes the record's trailing CRC16. Returns
// false on a null payload or a record length that is not the layout's.
bool hm_parse_realtime_payload(const HmModelLayout &layout, const uint8_t *payload, uint8_t len,
                               HmTelemetry *telemetry);
const char *hm_status_to_string(HmStatus status);

}  // namespace esphome::hoymiles_dtu
