// Native unit test for the production protocol decoder (components/hoymiles_dtu_base/protocol.cpp).
//
// This compiles and links the real component code off-device so the request framing, CRCs, frame
// parsing/assembly, and the 1-/2-/4-channel realtime decoders are tested directly (no Python
// re-implementation to drift out of sync). Run via `pytest tests/unit/test_native_protocol.py`,
// which compiles this file together with protocol.cpp.

#include "protocol.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace esphome {
// Deterministic stand-in for the on-device MAC helper referenced by hm_generate_dtu_serial.
void get_mac_address_raw(uint8_t *mac) {
  const uint8_t fake[6] = {0x24, 0x6F, 0x28, 0xAB, 0xCD, 0xEF};
  memcpy(mac, fake, sizeof(fake));
}
}  // namespace esphome

using namespace esphome::hoymiles_dtu;

static int g_failures = 0;

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      g_failures++; \
    } \
  } while (0)

static bool near(float a, float b, float eps = 0.001f) { return std::fabs(a - b) <= eps; }

#define CHECK_NEAR(a, b) \
  do { \
    if (!near((a), (b))) { \
      std::printf("FAIL %s:%d: %s (%.4f) != %s (%.4f)\n", __FILE__, __LINE__, #a, (double) (a), #b, (double) (b)); \
      g_failures++; \
    } \
  } while (0)

// Every field of one decoded channel / of the AC side.
#define CHECK_CHANNEL(t, c, udc, idc, pdc, yd, yt) \
  do { \
    CHECK_NEAR((t).channels[c].dc_voltage, udc); \
    CHECK_NEAR((t).channels[c].dc_current, idc); \
    CHECK_NEAR((t).channels[c].dc_power, pdc); \
    CHECK_NEAR((t).channels[c].yield_today, yd); \
    CHECK_NEAR((t).channels[c].yield_total, yt); \
  } while (0)
#define CHECK_AC(t, uac, f, pac, q, iac, pf, temp, evt) \
  do { \
    CHECK_NEAR((t).ac_voltage, uac); \
    CHECK_NEAR((t).ac_frequency, f); \
    CHECK_NEAR((t).ac_power, pac); \
    CHECK_NEAR((t).reactive_power, q); \
    CHECK_NEAR((t).ac_current, iac); \
    CHECK_NEAR((t).power_factor, pf); \
    CHECK_NEAR((t).temperature, temp); \
    CHECK((t).event_code == (evt)); \
  } while (0)

static void put16(uint8_t *buf, size_t off, uint16_t v) {
  buf[off] = (v >> 8) & 0xFF;
  buf[off + 1] = v & 0xFF;
}

static void put32(uint8_t *buf, size_t off, uint32_t v) {
  buf[off] = (v >> 24) & 0xFF;
  buf[off + 1] = (v >> 16) & 0xFF;
  buf[off + 2] = (v >> 8) & 0xFF;
  buf[off + 3] = v & 0xFF;
}

// Wrap raw record field bytes into one on-air fragment packet the way the inverter sends them:
// [0]=0x95, [1..4]=inverter id, [9]=fragment id (|0x80 marks the last), [10..]=field bytes, +CRC8.
static uint8_t build_fragment(uint64_t radio_id, uint8_t frame_id, bool last, const uint8_t *field, uint8_t field_len,
                              uint8_t *out) {
  memset(out, 0, 32);
  out[0] = 0x95;
  for (uint8_t i = 0; i < 4; i++) {
    out[1 + i] = (radio_id >> (8 * (i + 1))) & 0xFF;
  }
  out[9] = frame_id | (last ? 0x80 : 0x00);
  memcpy(&out[10], field, field_len);
  const uint8_t len = 10 + field_len + 1;
  out[len - 1] = hm_crc8(out, len - 1);
  return len;
}

static void test_dtu_serial() {
  // The last seven hex digits of the MAC, with A-F turned into 4-9, after a leading 8.
  CHECK(hm_generate_dtu_serial() == 0x88456789UL);
}

static void test_crc_vectors() {
  const uint8_t v8[] = {0x15, 0x01, 0x02, 0x03, 0x04};
  CHECK(hm_crc8(v8, sizeof(v8)) == 0x11);
  const uint8_t v16[] = {0x0b, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05};
  CHECK(hm_crc16(v16, sizeof(v16)) == 0x7BAF);
}

static void test_radio_id_and_address() {
  // Printed (hex) serial 0x116182806989 -> address 01 82 80 69 89 (proven against the live HM-1200).
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  CHECK(radio_id == 0x8969808201ULL);
  uint8_t addr[5];
  hm_radio_id_to_address(radio_id, addr);
  const uint8_t expected[5] = {0x01, 0x82, 0x80, 0x69, 0x89};
  CHECK(memcmp(addr, expected, 5) == 0);
}

// The request examples of docs/hoymiles-protocol.md.
static void test_documented_requests() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116100000000ULL);
  const uint32_t dtu = 0x80000000UL;
  HmPacket p;
  const uint8_t *pkt = p.data.data();

  const uint8_t realtime[27] = {0x15, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x80, 0x0B, 0x00, 0x6A, 0xDF,
                                0x40, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x54, 0xF3, 0x8C};
  p = hm_build_info_request(radio_id, dtu, HM_REAL_TIME_RUN_DATA_DEBUG, 0x6ADF40C0UL);
  CHECK(p.len == 27);
  CHECK(memcmp(pkt, realtime, 27) == 0);

  const uint8_t limit_hm[19] = {0x51, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x81,
                                0x0B, 0x00, 0x01, 0xF4, 0x00, 0x01, 0xAE, 0x80, 0x81};  // 50 %, not persistent
  p = hm_build_power_limit_request(radio_id, dtu, {500, false, false}, false);
  CHECK(p.len == 19);
  CHECK(memcmp(pkt, limit_hm, 19) == 0);
  const uint8_t limit_hms[19] = {0x51, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x81,
                                 0x0B, 0x00, 0x02, 0xBC, 0x00, 0x03, 0x3D, 0x81, 0x5A};  // 70 %, persistent
  p = hm_build_power_limit_request(radio_id, dtu, {700, false, true}, true);
  CHECK(p.len == 19);
  CHECK(memcmp(pkt, limit_hms, 19) == 0);
  // 0 % is a valid limit.
  p = hm_build_power_limit_request(radio_id, dtu, {0, false, false}, false);
  CHECK(p.len == 19);
  CHECK(pkt[12] == 0x00 && pkt[13] == 0x00);

  const uint8_t channel[15] = {0x56, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00,
                               0x00, 0x02, 0x15, 0x21, 0x14, 0x14, 0xE0};
  p = hm_build_channel_change_request(radio_id, dtu, HM_REGION_EU, 20);
  CHECK(p.len == 15);
  CHECK(memcmp(pkt, channel, 15) == 0);
}

static void test_realtime_request_byte_order() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  HmPacket p;
  const uint8_t *req = p.data.data();
  p = hm_build_info_request(radio_id, 0x83915460UL, HM_REAL_TIME_RUN_DATA_DEBUG, 0x12345678UL);
  CHECK(p.len == 27);
  CHECK(req[0] == 0x15);
  // [1..4] = LSB-first of (radio_id>>8); [5..8] = big-endian dtu_serial (Ahoy wire order).
  const uint8_t inv[4] = {0x82, 0x80, 0x69, 0x89};  // = inverter address[1..4], LSB-first of radio_id>>8
  const uint8_t dtu[4] = {0x83, 0x91, 0x54, 0x60};
  CHECK(memcmp(&req[1], inv, 4) == 0);
  CHECK(memcmp(&req[5], dtu, 4) == 0);
  CHECK(req[9] == 0x80 && req[10] == 0x0B && req[11] == 0x00);
  const uint8_t ts[4] = {0x12, 0x34, 0x56, 0x78};  // big-endian timestamp
  CHECK(memcmp(&req[12], ts, 4) == 0);
  const uint16_t crc16 = hm_crc16(&req[10], 14);
  CHECK(req[24] == ((crc16 >> 8) & 0xFF) && req[25] == (crc16 & 0xFF));
  CHECK(req[26] == hm_crc8(req, 26));
}

static void test_power_limit_request() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  HmPacket p;
  const uint8_t *pkt = p.data.data();
  p = hm_build_power_limit_request(radio_id, 0x83915460UL, {1000, false, true}, false);
  CHECK(p.len == 19);
  CHECK(pkt[0] == 0x51);
  const uint8_t inv[4] = {0x82, 0x80, 0x69, 0x89};  // = inverter address[1..4], LSB-first of radio_id>>8
  CHECK(memcmp(&pkt[1], inv, 4) == 0);
  CHECK(pkt[9] == 0x81 && pkt[10] == 0x0B && pkt[11] == 0x00);
  CHECK(pkt[12] == 0x03 && pkt[13] == 0xE8);  // 100% -> 1000 (0x03E8)
  CHECK(pkt[14] == 0x01 && pkt[15] == 0x01);  // persistent
  const uint16_t crc16 = hm_crc16(&pkt[10], 6);
  CHECK(pkt[16] == ((crc16 >> 8) & 0xFF) && pkt[17] == (crc16 & 0xFF));
  CHECK(pkt[18] == hm_crc8(pkt, 18));
  // Non-persistent uses control 0x0001, and percent is rejected above 100.
  p = hm_build_power_limit_request(radio_id, 0x83915460UL, {500, false, false}, false);
  CHECK(p.len == 19);
  CHECK(pkt[15] == 0x01 && pkt[14] == 0x00);
  p = hm_build_power_limit_request(radio_id, 0x83915460UL, {1010, false, true}, false);
  CHECK(p.len == 0);

  // HMS inverters encode RelativPersistent as 0x0003 instead of the HM 0x0101, and share the
  // 0x0001 non-persistent word (OpenDTU ActivePowerControlCommand).
  p = hm_build_power_limit_request(radio_id, 0x83915460UL, {700, false, true}, true);
  CHECK(p.len == 19);
  CHECK(pkt[12] == 0x02 && pkt[13] == 0xBC);  // 70% -> 700 (0x02BC)
  CHECK(pkt[14] == 0x00 && pkt[15] == 0x03);
  CHECK(pkt[18] == hm_crc8(pkt, 18));
  p = hm_build_power_limit_request(radio_id, 0x83915460UL, {700, false, false}, true);
  CHECK(p.len == 19);
  CHECK(pkt[14] == 0x00 && pkt[15] == 0x01);

  // Watts: only the type differs, and 100 is no bound.
  for (const bool hms : {false, true}) {
    p = hm_build_power_limit_request(radio_id, 0x83915460UL, {8000, true, false}, hms);
    CHECK(p.len == 19);
    CHECK(pkt[12] == 0x1F && pkt[13] == 0x40);  // 800 W -> 8000 (0x1F40)
    CHECK(pkt[14] == 0x00 && pkt[15] == 0x00);
    CHECK(pkt[18] == hm_crc8(pkt, 18));
    p = hm_build_power_limit_request(radio_id, 0x83915460UL, {8000, true, true}, hms);
    CHECK(pkt[14] == (hms ? 0x00 : 0x01) && pkt[15] == (hms ? 0x02 : 0x00));
  }
}

static void test_channel_change_request() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x114482806989ULL);
  HmPacket p;
  const uint8_t *pkt = p.data.data();
  // EU: 865.00 MHz is channel 20 above the 860 MHz base.
  p = hm_build_channel_change_request(radio_id, 0x83915460UL, HM_REGION_EU, 20);
  CHECK(p.len == 15);
  CHECK(pkt[0] == 0x56);
  const uint8_t inv[4] = {0x82, 0x80, 0x69, 0x89};
  CHECK(memcmp(&pkt[1], inv, 4) == 0);
  const uint8_t dtu[4] = {0x83, 0x91, 0x54, 0x60};
  CHECK(memcmp(&pkt[5], dtu, 4) == 0);
  CHECK(pkt[9] == 0x02 && pkt[10] == 0x15 && pkt[11] == 0x21);  // 860 MHz band magic
  CHECK(pkt[12] == 20 && pkt[13] == 0x14);
  // Only a CRC8 over the whole packet - no CRC16 over the control data.
  CHECK(pkt[14] == hm_crc8(pkt, 14));
  // The 900 MHz bands carry different band bytes.
  p = hm_build_channel_change_request(radio_id, 0x83915460UL, HM_REGION_US, 72);
  CHECK(p.len == 15);
  CHECK(pkt[9] == 0x03 && pkt[10] == 0x17 && pkt[11] == 0x3C && pkt[12] == 72);
  p = hm_build_channel_change_request(radio_id, 0x83915460UL, HM_REGION_BRAZIL, 72);
  CHECK(p.len == 15);
  CHECK(pkt[9] == 0x03);
}

// The CMT2300A has no hardware address filter, so replies are matched on the DTU serial the
// inverter echoes back in [5..8].
static void test_packet_addressed_to_dtu() {
  uint8_t pkt[16];
  memset(pkt, 0, sizeof(pkt));
  pkt[0] = 0x95;
  pkt[5] = 0x83;
  pkt[6] = 0x91;
  pkt[7] = 0x54;
  pkt[8] = 0x60;
  CHECK(hm_packet_addressed_to_dtu(pkt, sizeof(pkt), 0x83915460UL));
  CHECK(!hm_packet_addressed_to_dtu(pkt, sizeof(pkt), 0x83915461UL));
  CHECK(!hm_packet_addressed_to_dtu(pkt, 8, 0x83915460UL));  // too short to hold the field
  CHECK(!hm_packet_addressed_to_dtu(nullptr, sizeof(pkt), 0x83915460UL));
}

// HMS records are laid out differently from HM records with the same channel count: the DC
// channels interleave, and the 4-channel model reports a voltage per input instead of per MPPT
// pair. Offsets per Ahoy hms{1,2,4}chAssignment / OpenDTU HMS_{1CH,2CH,4CH}.
static void test_decode_hms_1ch_v2() {
  uint8_t p[44];
  memset(p, 0, sizeof(p));
  put16(p, 2, 3600);     // udc 360.0
  put16(p, 6, 410);      // idc 4.10
  put16(p, 10, 1470);    // pdc 147.0
  put32(p, 14, 260000);  // yt 260.000
  put16(p, 22, 950);     // yd 950
  put16(p, 26, 2301);    // uac 230.1
  put16(p, 28, 5002);    // f 50.02
  put16(p, 30, 1450);    // pac 145.0
  put16(p, 32, 40);      // q 4.0
  put16(p, 34, 63);      // iac 0.63
  put16(p, 36, 995);     // pf 0.995
  put16(p, 38, 322);     // temp 32.2
  put16(p, 40, 7);       // evt
  HmTelemetry t;
  CHECK(HMS_V2_1CH_LAYOUT.channel_count == 1);
  CHECK(hm_parse_realtime_payload(HMS_V2_1CH_LAYOUT, p, 42, &t));
  CHECK_CHANNEL(t, 0, 360.0f, 4.1f, 147.0f, 950.0f, 260.0f);
  CHECK_AC(t, 230.1f, 50.02f, 145.0f, 4.0f, 0.63f, 0.995f, 32.2f, 7);
  CHECK(!hm_parse_realtime_payload(HMS_V2_1CH_LAYOUT, p, 41, &t));

  // A real HMS-500 v2 record with its CRC16 (OpenDTU issue 1148).
  const uint8_t real[44] = {0x00, 0x01, 0x01, 0x7D, 0x00, 0x00, 0x00, 0xDD, 0x00, 0x00, 0x03, 0x4D, 0x00, 0x00, 0x00,
                            0x00, 0x33, 0xB1, 0x00, 0x00, 0x00, 0x00, 0x03, 0x79, 0x00, 0x00, 0x09, 0x19, 0x13, 0x83,
                            0x03, 0x20, 0x00, 0x00, 0x00, 0x22, 0x03, 0xE7, 0x01, 0x9D, 0x00, 0x59, 0x00, 0x37};
  CHECK(hm_payload_crc_valid(real, sizeof(real)));
  CHECK(hm_parse_realtime_payload(HMS_V2_1CH_LAYOUT, real, sizeof(real) - 2, &t));
  CHECK_NEAR(t.channels[0].dc_voltage, 38.1f);
  CHECK_NEAR(t.channels[0].dc_current, 2.21f);
  CHECK_NEAR(t.channels[0].dc_power, 84.5f);
  CHECK_NEAR(t.yield_today, 889.0f);
  CHECK_NEAR(t.yield_total, 13.233f);
  CHECK_NEAR(t.ac_voltage, 232.9f);
  CHECK_NEAR(t.ac_frequency, 49.95f);
  CHECK_NEAR(t.ac_power, 80.0f);
  CHECK_NEAR(t.reactive_power, 0.0f);
  CHECK_NEAR(t.ac_current, 0.34f);
  CHECK_NEAR(t.power_factor, 0.999f);
  CHECK_NEAR(t.temperature, 41.3f);
  CHECK(t.event_code == 89);
}

// Only the model's own record length is accepted, so a record from another model is never published.
static void test_record_length() {
  uint8_t p[80];
  memset(p, 0, sizeof(p));
  HmTelemetry t;
  const struct {
    const HmModelLayout &layout;
    uint8_t len;
  } cases[] = {{HM_1CH_LAYOUT, 30},     {HM_2CH_LAYOUT, 42},  {HM_4CH_LAYOUT, 62},
               {HMS_V2_1CH_LAYOUT, 42}, {HMS_2CH_LAYOUT, 42}, {HMS_4CH_LAYOUT, 66}};
  for (const auto &c : cases) {
    CHECK(hm_parse_realtime_payload(c.layout, p, c.len, &t));
    CHECK(!hm_parse_realtime_payload(c.layout, p, c.len - 1, &t));
    CHECK(!hm_parse_realtime_payload(c.layout, p, c.len + 1, &t));
    CHECK(!hm_parse_realtime_payload(c.layout, p, c.len + 2, &t));  // the CRC16 must not be counted
  }
  CHECK(hm_parse_realtime_payload(HERF_1CH_LAYOUT, p, 44, &t));  // exact length unknown, only a minimum
}

static void test_decode_hms_2ch() {
  uint8_t p[44];
  memset(p, 0, sizeof(p));
  put16(p, 2, 3400);     // ch1 udc 340.0
  put16(p, 6, 480);      // ch1 idc 4.80
  put16(p, 10, 1630);    // ch1 pdc 163.0
  put32(p, 14, 300000);  // ch1 yt 300.000
  put16(p, 22, 700);     // ch1 yd 700
  put16(p, 4, 3450);     // ch2 udc 345.0
  put16(p, 8, 500);      // ch2 idc 5.00
  put16(p, 12, 1720);    // ch2 pdc 172.0
  put32(p, 18, 310000);  // ch2 yt 310.000
  put16(p, 24, 750);     // ch2 yd 750
  put16(p, 26, 2310);    // uac 231.0
  put16(p, 28, 5000);    // f 50.00
  put16(p, 30, 3300);    // pac 330.0
  put16(p, 32, 70);      // q 7.0
  put16(p, 34, 143);     // iac 1.43
  put16(p, 36, 990);     // pf 0.990
  put16(p, 38, 335);     // temp 33.5
  put16(p, 40, 2);       // evt
  HmTelemetry t;
  CHECK(HMS_2CH_LAYOUT.channel_count == 2);
  CHECK(hm_parse_realtime_payload(HMS_2CH_LAYOUT, p, 42, &t));
  CHECK_CHANNEL(t, 0, 340.0f, 4.8f, 163.0f, 700.0f, 300.0f);
  CHECK_CHANNEL(t, 1, 345.0f, 5.0f, 172.0f, 750.0f, 310.0f);
  CHECK_AC(t, 231.0f, 50.0f, 330.0f, 7.0f, 1.43f, 0.99f, 33.5f, 2);
  CHECK_NEAR(t.yield_today, 1450.0f);
  CHECK_NEAR(t.yield_total, 610.0f);
  // The same bytes decoded as an HM 2-channel record must NOT match: the families differ.
  HmTelemetry hm;
  CHECK(hm_parse_realtime_payload(HM_2CH_LAYOUT, p, 42, &hm));
  CHECK(!near(hm.channels[0].dc_current, t.channels[0].dc_current));
}

// OpenDTU: HMS_1CH.cpp has the offsets of HM_1CH.cpp, HERF_2CH.cpp those of HMS_2CH.cpp, and
// HERF_4CH is a subclass of HM_4CH.
static void test_shared_layouts() {
  CHECK(memcmp(&HMS_1CH_LAYOUT, &HM_1CH_LAYOUT, sizeof(HmModelLayout)) == 0);
  CHECK(memcmp(&HERF_2CH_LAYOUT, &HMS_2CH_LAYOUT, sizeof(HmModelLayout)) == 0);
  CHECK(memcmp(&HERF_4CH_LAYOUT, &HM_4CH_LAYOUT, sizeof(HmModelLayout)) == 0);
}

// HERF-300 per OpenDTU HERF_1CH.cpp: HMS-450/500 v2 DC offsets, 2-channel AC offsets, and both
// reactive power and the event code read from offset 40.
static void test_decode_herf_1ch() {
  uint8_t p[44];
  memset(p, 0, sizeof(p));
  put16(p, 2, 3300);     // udc 330.0
  put16(p, 6, 520);      // idc 5.20
  put16(p, 10, 1716);    // pdc 171.6
  put32(p, 14, 120000);  // yt 120.000
  put16(p, 22, 640);     // yd 640
  put16(p, 26, 2298);    // uac 229.8
  put16(p, 28, 4998);    // f 49.98
  put16(p, 30, 1650);    // pac 165.0
  put16(p, 34, 72);      // iac 0.72
  put16(p, 36, 998);     // pf 0.998
  put16(p, 38, 287);     // temp 28.7
  put16(p, 40, 25);      // q 2.5 and evt 25 (same slot)
  HmTelemetry t;
  CHECK(HERF_1CH_LAYOUT.channel_count == 1);
  CHECK(hm_parse_realtime_payload(HERF_1CH_LAYOUT, p, 42, &t));
  CHECK_CHANNEL(t, 0, 330.0f, 5.2f, 171.6f, 640.0f, 120.0f);
  CHECK_AC(t, 229.8f, 49.98f, 165.0f, 2.5f, 0.72f, 0.998f, 28.7f, 25);
  CHECK(!hm_parse_realtime_payload(HERF_1CH_LAYOUT, p, 41, &t));
}

// Packets that are only wrong in their fragment number or length: the CRC8 is valid.
static void test_frame_limits() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  const uint8_t data[4] = {1, 2, 3, 4};
  uint8_t packet[32];
  HmFrame frame;
  uint8_t len = build_fragment(radio_id, 0, true, data, sizeof(data), packet);
  CHECK(!hm_parse_frame(packet, len, radio_id, &frame));
  len = build_fragment(radio_id, HM_MAX_FRAME_COUNT, true, data, sizeof(data), packet);
  CHECK(hm_parse_frame(packet, len, radio_id, &frame));
  CHECK(frame.id == HM_MAX_FRAME_COUNT && frame.last);
  len = build_fragment(radio_id, HM_MAX_FRAME_COUNT + 1, true, data, sizeof(data), packet);
  CHECK(!hm_parse_frame(packet, len, radio_id, &frame));

  // One data byte is the shortest fragment.
  len = build_fragment(radio_id, 1, true, data, 1, packet);
  CHECK(hm_parse_frame(packet, len, radio_id, &frame));
  CHECK(frame.len == 1);
  len = build_fragment(radio_id, 1, true, data, 0, packet);
  CHECK(!hm_parse_frame(packet, len, radio_id, &frame));
}

static HmFrame make_frame(uint8_t id, bool last, uint8_t len, uint8_t fill) {
  HmFrame frame;
  frame.id = id;
  frame.last = last;
  frame.len = len;
  frame.data.fill(fill);
  return frame;
}

static void test_assembly_limits() {
  uint8_t payload[HM_MAX_PAYLOAD_SIZE + 32];
  uint8_t len = 0;
  HmFrameAssembler assembler;
  for (uint8_t id = 1; id <= 4; id++) {
    assembler.add(make_frame(id, id == 4, HM_MAX_FRAME_DATA, id));
  }
  // Four full fragments fill the buffer exactly; one byte less is too small.
  CHECK(assembler.assemble(payload, 4 * HM_MAX_FRAME_DATA, &len));
  CHECK(len == 4 * HM_MAX_FRAME_DATA);
  CHECK(payload[0] == 1 && payload[len - 1] == 4);
  CHECK(!assembler.assemble(payload, 4 * HM_MAX_FRAME_DATA - 1, &len));
  // Ten overflow the hub's buffer: refused, and nothing is written behind it.
  static_assert(10 * HM_MAX_FRAME_DATA > HM_MAX_PAYLOAD_SIZE);
  assembler.reset();
  for (uint8_t id = 1; id <= 10; id++) {
    assembler.add(make_frame(id, id == 10, HM_MAX_FRAME_DATA, id));
  }
  CHECK(assembler.complete());
  memset(payload, 0xEE, sizeof(payload));
  CHECK(!assembler.assemble(payload, HM_MAX_PAYLOAD_SIZE, &len));
  for (size_t i = HM_MAX_PAYLOAD_SIZE; i < sizeof(payload); i++) {
    CHECK(payload[i] == 0xEE);
  }
}

static void test_assembler() {
  using AddResult = HmFrameAssembler::AddResult;
  uint8_t payload[HM_MAX_PAYLOAD_SIZE];
  uint8_t len = 0;
  HmFrameAssembler assembler;
  CHECK(assembler.received() == 0 && assembler.expected() == HM_MAX_FRAME_COUNT && !assembler.complete());
  CHECK(!assembler.assemble(payload, sizeof(payload), &len));

  // Out of order: the last frame first sets the count, a gap keeps the record incomplete.
  CHECK(assembler.add(make_frame(3, true, 2, 0x33)) == AddResult::ADD_RESULT_ACCEPTED);
  CHECK(assembler.expected() == 3);
  CHECK(assembler.add(make_frame(1, false, 2, 0x11)) == AddResult::ADD_RESULT_ACCEPTED);
  CHECK(assembler.received() == 2 && !assembler.complete());
  CHECK(!assembler.assemble(payload, sizeof(payload), &len));
  // Past the last frame, id 0 and empty frames are rejected and change nothing.
  CHECK(assembler.add(make_frame(4, false, 2, 0x44)) == AddResult::ADD_RESULT_REJECTED);
  CHECK(assembler.add(make_frame(0, false, 2, 0x00)) == AddResult::ADD_RESULT_REJECTED);
  CHECK(assembler.add(make_frame(2, false, 0, 0x22)) == AddResult::ADD_RESULT_REJECTED);
  CHECK(assembler.received() == 2);
  // A repeated id replaces the earlier copy.
  CHECK(assembler.add(make_frame(2, false, 2, 0x99)) == AddResult::ADD_RESULT_ACCEPTED);
  CHECK(assembler.add(make_frame(2, false, 1, 0x22)) == AddResult::ADD_RESULT_DUPLICATE);
  CHECK(assembler.received() == 3 && assembler.complete());
  CHECK(assembler.assemble(payload, sizeof(payload), &len));
  const uint8_t expected[5] = {0x11, 0x11, 0x22, 0x33, 0x33};
  CHECK(len == sizeof(expected) && memcmp(payload, expected, sizeof(expected)) == 0);

  // A last frame arriving after higher ids drops them: they came from another reply.
  assembler.reset();
  CHECK(assembler.received() == 0 && assembler.expected() == HM_MAX_FRAME_COUNT);
  assembler.add(make_frame(1, false, 1, 0x11));
  assembler.add(make_frame(4, false, 1, 0x44));
  assembler.add(make_frame(3, false, 1, 0x33));
  CHECK(assembler.received() == 3);
  CHECK(assembler.add(make_frame(2, true, 1, 0x22)) == AddResult::ADD_RESULT_ACCEPTED);
  CHECK(assembler.expected() == 2 && assembler.received() == 2 && assembler.complete());
  CHECK(assembler.assemble(payload, sizeof(payload), &len));
  CHECK(len == 2 && payload[0] == 0x11 && payload[1] == 0x22);

  // Without a last frame, HM_MAX_FRAME_COUNT frames are a complete record.
  assembler.reset();
  for (uint8_t id = 1; id <= HM_MAX_FRAME_COUNT; id++) {
    assembler.add(make_frame(id, false, 1, id));
  }
  CHECK(assembler.complete());
}

static void test_decode_hms_4ch() {
  uint8_t p[68];
  memset(p, 0, sizeof(p));
  put16(p, 2, 3300);     // ch1 udc 330.0
  put16(p, 6, 300);      // ch1 idc 3.00
  put16(p, 10, 990);     // ch1 pdc 99.0
  put32(p, 14, 100000);  // ch1 yt 100.000
  put16(p, 22, 400);     // ch1 yd 400
  put16(p, 4, 3320);     // ch2 udc 332.0
  put16(p, 8, 310);      // ch2 idc 3.10
  put16(p, 12, 1020);    // ch2 pdc 102.0
  put32(p, 18, 110000);  // ch2 yt 110.000
  put16(p, 24, 420);     // ch2 yd 420
  put16(p, 26, 3280);    // ch3 udc 328.0
  put16(p, 30, 320);     // ch3 idc 3.20
  put16(p, 34, 1050);    // ch3 pdc 105.0
  put32(p, 38, 120000);  // ch3 yt 120.000
  put16(p, 46, 430);     // ch3 yd 430
  put16(p, 28, 3260);    // ch4 udc 326.0 (its own voltage, unlike the HM 4-channel layout)
  put16(p, 32, 330);     // ch4 idc 3.30
  put16(p, 36, 1080);    // ch4 pdc 108.0
  put32(p, 42, 130000);  // ch4 yt 130.000
  put16(p, 48, 440);     // ch4 yd 440
  put16(p, 50, 2320);    // uac 232.0
  put16(p, 52, 4999);    // f 49.99
  put16(p, 54, 4100);    // pac 410.0
  put16(p, 56, 90);      // q 9.0
  put16(p, 58, 177);     // iac 1.77
  put16(p, 60, 985);     // pf 0.985
  put16(p, 62, 341);     // temp 34.1
  put16(p, 64, 3);       // evt
  HmTelemetry t;
  CHECK(HMS_4CH_LAYOUT.channel_count == 4);
  CHECK(hm_parse_realtime_payload(HMS_4CH_LAYOUT, p, 66, &t));
  CHECK_CHANNEL(t, 0, 330.0f, 3.0f, 99.0f, 400.0f, 100.0f);
  CHECK_CHANNEL(t, 1, 332.0f, 3.1f, 102.0f, 420.0f, 110.0f);
  CHECK_CHANNEL(t, 2, 328.0f, 3.2f, 105.0f, 430.0f, 120.0f);
  CHECK_CHANNEL(t, 3, 326.0f, 3.3f, 108.0f, 440.0f, 130.0f);
  CHECK_AC(t, 232.0f, 49.99f, 410.0f, 9.0f, 1.77f, 0.985f, 34.1f, 3);
  CHECK_NEAR(t.yield_today, 1690.0f);
  CHECK_NEAR(t.yield_total, 460.0f);
  CHECK(!hm_parse_realtime_payload(HMS_4CH_LAYOUT, p, 65, &t));
}

static void test_frame_parse_and_assembly() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  uint8_t f1[32], f2[32];
  const uint8_t d1[4] = {0xAA, 0xBB, 0xCC, 0xDD};
  const uint8_t d2[3] = {0x11, 0x22, 0x33};
  const uint8_t l1 = build_fragment(radio_id, 1, false, d1, sizeof(d1), f1);
  const uint8_t l2 = build_fragment(radio_id, 2, true, d2, sizeof(d2), f2);

  HmFrame fr1, fr2;
  CHECK(hm_parse_frame(f1, l1, radio_id, &fr1));
  CHECK(fr1.id == 1 && fr1.len == 4 && !fr1.last && memcmp(fr1.data.data(), d1, 4) == 0);
  CHECK(hm_parse_frame(f2, l2, radio_id, &fr2));
  CHECK(fr2.id == 2 && fr2.len == 3 && fr2.last);

  // Wrong header, bad CRC, wrong inverter id, and too-short packets are rejected.
  HmFrame junk;
  uint8_t bad[32];
  memcpy(bad, f1, l1);
  bad[0] = 0x94;
  CHECK(!hm_parse_frame(bad, l1, radio_id, &junk));
  memcpy(bad, f1, l1);
  bad[l1 - 1] ^= 0xFF;
  CHECK(!hm_parse_frame(bad, l1, radio_id, &junk));
  CHECK(!hm_parse_frame(f1, l1, radio_id ^ 0xFF00ULL, &junk));
  CHECK(!hm_parse_frame(f1, 8, radio_id, &junk));
  // Longer than any radio delivers: rejected instead of overrunning the fragment buffer.
  uint8_t big[40] = {};
  memcpy(big, f1, l1);
  big[39] = hm_crc8(big, 39);
  CHECK(!hm_parse_frame(big, sizeof(big), radio_id, &junk));
  // The largest real fragment (32-byte packet) carries exactly HM_MAX_FRAME_DATA record bytes.
  uint8_t full[HM_MAX_FRAME_DATA];
  memset(full, 0x5A, sizeof(full));
  uint8_t f_full[32];
  const uint8_t l_full = build_fragment(radio_id, 3, false, full, sizeof(full), f_full);
  CHECK(l_full == HM_MAX_PACKET_SIZE);
  CHECK(hm_parse_frame(f_full, l_full, radio_id, &junk));
  CHECK(junk.id == 3 && junk.len == HM_MAX_FRAME_DATA && memcmp(junk.data.data(), full, sizeof(full)) == 0);

  // Assembly concatenates by ascending id and fails on a gap.
  HmFrameAssembler assembler;
  uint8_t payload[16];
  uint8_t plen = 0;
  assembler.add(fr2);                                           // out of order on purpose
  CHECK(!assembler.assemble(payload, sizeof(payload), &plen));  // id 1 missing
  assembler.add(fr1);
  CHECK(assembler.assemble(payload, sizeof(payload), &plen));
  CHECK(plen == 7);
  const uint8_t expected[7] = {0xAA, 0xBB, 0xCC, 0xDD, 0x11, 0x22, 0x33};
  CHECK(memcmp(payload, expected, 7) == 0);
}

static void test_dev_control_response() {
  // Example reply from docs/hoymiles-protocol.md, with the doc's dummy ids (inverter id 00 00 00 00,
  // i.e. radio id 0x01; DTU 80 00 00 00) accepting an active-power limit: [10]=[11]=0, [12]=0x0B,
  // [13]=0. Its CRC8 (0xDB) is checked too.
  uint8_t reply[15] = {0xD1, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x81, 0x00, 0x00, 0x0B, 0x00, 0xDB};
  const uint64_t doc_radio_id = 0x0000000001ULL;
  CHECK(reply[14] == hm_crc8(reply, 14));
  bool accepted = false;
  CHECK(hm_parse_dev_control_response(reply, sizeof(reply), doc_radio_id, &accepted));
  CHECK(accepted);

  // Any non-zero status byte makes it a valid reply that rejects the limit.
  for (uint8_t status_index : {10, 11, 13}) {
    uint8_t rejected[15];
    memcpy(rejected, reply, sizeof(reply));
    rejected[status_index] = 0x01;
    rejected[14] = hm_crc8(rejected, 14);
    accepted = true;
    CHECK(hm_parse_dev_control_response(rejected, sizeof(rejected), doc_radio_id, &accepted));
    CHECK(!accepted);
  }

  // Not an answer at all: bad CRC8, another inverter, another opcode or sub-command, too short.
  uint8_t bad[15];
  memcpy(bad, reply, sizeof(reply));
  bad[14] ^= 0xFF;
  CHECK(!hm_parse_dev_control_response(bad, sizeof(bad), doc_radio_id, &accepted));
  CHECK(!hm_parse_dev_control_response(reply, sizeof(reply), hm_radio_id_from_serial(0x116182806989ULL), &accepted));
  memcpy(bad, reply, sizeof(reply));
  bad[0] = 0x95;
  bad[14] = hm_crc8(bad, 14);
  CHECK(!hm_parse_dev_control_response(bad, sizeof(bad), doc_radio_id, &accepted));
  memcpy(bad, reply, sizeof(reply));
  bad[12] = 0x00;
  bad[14] = hm_crc8(bad, 14);
  CHECK(!hm_parse_dev_control_response(bad, sizeof(bad), doc_radio_id, &accepted));
  CHECK(!hm_parse_dev_control_response(reply, 14, doc_radio_id, &accepted));
  // One byte short, with a valid CRC8.
  memcpy(bad, reply, sizeof(reply));
  bad[13] = hm_crc8(bad, 13);
  CHECK(!hm_parse_dev_control_response(bad, 14, doc_radio_id, &accepted));
  CHECK(!hm_parse_dev_control_response(nullptr, 15, doc_radio_id, &accepted));
}

static void test_decode_1ch() {
  uint8_t p[32];
  memset(p, 0, sizeof(p));
  put16(p, 2, 400);      // udc 40.0 V
  put16(p, 4, 850);      // idc 8.50 A
  put16(p, 6, 3400);     // pdc 340.0 W
  put32(p, 8, 888600);   // yt 888.600 kWh
  put16(p, 12, 1234);    // yd 1234 Wh
  put16(p, 14, 2382);    // uac 238.2 V
  put16(p, 16, 4999);    // f 49.99 Hz
  put16(p, 18, 3350);    // pac 335.0 W
  put16(p, 20, 0xFF68);  // q -15.2 var
  put16(p, 22, 141);     // iac 1.41 A
  put16(p, 24, 999);     // pf 0.999
  put16(p, 26, 313);     // temp 31.3 C
  put16(p, 28, 5);       // evt
  HmTelemetry t;
  CHECK(HM_1CH_LAYOUT.channel_count == 1);
  CHECK(hm_parse_realtime_payload(HM_1CH_LAYOUT, p, 30, &t));
  CHECK_CHANNEL(t, 0, 40.0f, 8.5f, 340.0f, 1234.0f, 888.6f);
  // Only Q carries the sign, as an HMS-450-1T sent it (OpenDTU issue 2091).
  CHECK_AC(t, 238.2f, 49.99f, 335.0f, -15.2f, 1.41f, 0.999f, 31.3f, 5);
  CHECK_NEAR(t.yield_today, 1234.0f);
  CHECK_NEAR(t.yield_total, 888.6f);
  // Below the minimum record length must fail.
  CHECK(!hm_parse_realtime_payload(HM_1CH_LAYOUT, p, 29, &t));
}

static void test_decode_2ch() {
  uint8_t p[44];
  memset(p, 0, sizeof(p));
  put16(p, 2, 3500);     // ch1 udc 350.0
  put16(p, 4, 500);      // ch1 idc 5.00
  put16(p, 6, 1750);     // ch1 pdc 175.0
  put32(p, 14, 400000);  // ch1 yt 400.000
  put16(p, 22, 600);     // ch1 yd 600
  put16(p, 8, 3480);     // ch2 udc 348.0
  put16(p, 10, 520);     // ch2 idc 5.20
  put16(p, 12, 1800);    // ch2 pdc 180.0
  put32(p, 18, 410000);  // ch2 yt 410.000
  put16(p, 24, 650);     // ch2 yd 650
  put16(p, 26, 2300);    // uac 230.0
  put16(p, 28, 5001);    // f 50.01
  put16(p, 30, 3550);    // pac 355.0
  put16(p, 32, 50);      // q 5.0
  put16(p, 34, 155);     // iac 1.55
  put16(p, 36, 980);     // pf 0.980
  put16(p, 38, 280);     // temp 28.0
  put16(p, 40, 6);       // evt
  HmTelemetry t;
  CHECK(HM_2CH_LAYOUT.channel_count == 2);
  CHECK(hm_parse_realtime_payload(HM_2CH_LAYOUT, p, 42, &t));
  CHECK_CHANNEL(t, 0, 350.0f, 5.0f, 175.0f, 600.0f, 400.0f);
  CHECK_CHANNEL(t, 1, 348.0f, 5.2f, 180.0f, 650.0f, 410.0f);
  CHECK_AC(t, 230.0f, 50.01f, 355.0f, 5.0f, 1.55f, 0.98f, 28.0f, 6);
  CHECK_NEAR(t.yield_today, 1250.0f);
  CHECK_NEAR(t.yield_total, 810.0f);
}

static void test_decode_4ch() {
  uint8_t p[64];
  memset(p, 0, sizeof(p));
  put16(p, 2, 3300);     // ch1 udc 330.0
  put16(p, 4, 250);      // ch1 idc 2.50
  put16(p, 8, 800);      // ch1 pdc 80.0
  put32(p, 12, 100000);  // ch1 yt 100.000
  put16(p, 20, 100);     // ch1 yd 100
  put16(p, 6, 260);      // ch2 idc 2.60 (udc shared with ch1)
  put16(p, 10, 850);     // ch2 pdc 85.0
  put32(p, 16, 110000);  // ch2 yt 110.000
  put16(p, 22, 110);     // ch2 yd 110
  put16(p, 24, 3400);    // ch3 udc 340.0
  put16(p, 26, 270);     // ch3 idc 2.70
  put16(p, 30, 900);     // ch3 pdc 90.0
  put32(p, 34, 120000);  // ch3 yt 120.000
  put16(p, 42, 120);     // ch3 yd 120
  put16(p, 28, 280);     // ch4 idc 2.80 (udc shared with ch3)
  put16(p, 32, 950);     // ch4 pdc 95.0
  put32(p, 38, 130000);  // ch4 yt 130.000
  put16(p, 44, 130);     // ch4 yd 130
  put16(p, 46, 2382);    // uac 238.2
  put16(p, 48, 4999);    // f 49.99
  put16(p, 50, 3550);    // pac 355.0
  put16(p, 52, 120);     // q 12.0
  put16(p, 54, 155);     // iac 1.55
  put16(p, 56, 990);     // pf 0.990
  put16(p, 58, 313);     // temp 31.3
  put16(p, 60, 7);       // evt
  HmTelemetry t;
  CHECK(HM_4CH_LAYOUT.channel_count == 4);
  CHECK(hm_parse_realtime_payload(HM_4CH_LAYOUT, p, 62, &t));
  // Inputs 1/2 and 3/4 share a voltage.
  CHECK_CHANNEL(t, 0, 330.0f, 2.5f, 80.0f, 100.0f, 100.0f);
  CHECK_CHANNEL(t, 1, 330.0f, 2.6f, 85.0f, 110.0f, 110.0f);
  CHECK_CHANNEL(t, 2, 340.0f, 2.7f, 90.0f, 120.0f, 120.0f);
  CHECK_CHANNEL(t, 3, 340.0f, 2.8f, 95.0f, 130.0f, 130.0f);
  CHECK_AC(t, 238.2f, 49.99f, 355.0f, 12.0f, 1.55f, 0.99f, 31.3f, 7);
  CHECK_NEAR(t.yield_today, 460.0f);
  CHECK_NEAR(t.yield_total, 460.0f);
  // Negative temperature (two's complement) decodes as a signed value.
  put16(p, 58, 0xFFCE);  // -50 -> -5.0 C
  CHECK(hm_parse_realtime_payload(HM_4CH_LAYOUT, p, 62, &t));
  CHECK_NEAR(t.temperature, -5.0f);
}

// Real 4-fragment HM-1200 realtime record captured on-air 2026-07-01 (serial 116182806989). Runs
// the full receive path (per-fragment CRC8 check -> assemble -> decode) and asserts the exact values
// the device logged for this exchange: "AC 236.8V 49.99Hz 15.2W 0.06A 19.8var pf=0.61 | DC 16.0W |
// 27.1C | YieldToday 18Wh YieldTotal 888.664kWh | evt=3".
static void test_decode_4ch_golden_capture() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  const uint8_t fragments[4][27] = {
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x01, 0x00, 0x01, 0x01, 0x70,
       0x00, 0x15, 0x00, 0x01, 0x00, 0x4D, 0x00, 0x05, 0x00, 0x06, 0xC6, 0xD6, 0xAE},
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x02, 0x00, 0x00, 0x07, 0x58,
       0x00, 0x09, 0x00, 0x00, 0x01, 0x6D, 0x00, 0x01, 0x00, 0x14, 0x00, 0x05, 0xBD},
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x03, 0x00, 0x49, 0x00, 0x00,
       0x33, 0x83, 0x00, 0x06, 0x8D, 0xA7, 0x00, 0x00, 0x00, 0x09, 0x09, 0x40, 0x03},
      {0x95, 0x82, 0x80, 0x69, 0x89, 0x82, 0x80, 0x69, 0x89, 0x84, 0x13, 0x87, 0x00, 0x98,
       0x00, 0xC6, 0x00, 0x06, 0x02, 0x63, 0x01, 0x0F, 0x00, 0x03, 0x86, 0x4B, 0x7C},
  };
  HmFrame frames[4];
  HmFrameAssembler assembler;
  for (uint8_t i = 0; i < 4; i++) {
    CHECK(hm_parse_frame(fragments[i], 27, radio_id, &frames[i]));  // real per-fragment CRC8 must pass
    CHECK(frames[i].id == i + 1 && frames[i].len == 16 && frames[i].last == (i == 3));
    assembler.add(frames[i]);
  }
  uint8_t payload[HM_MAX_PAYLOAD_SIZE];
  uint8_t plen = 0;
  CHECK(assembler.assemble(payload, sizeof(payload), &plen));
  CHECK(plen == 64);
  // The record ends in a CRC16 over everything before it (86 4B here).
  CHECK(hm_payload_crc_valid(payload, plen));
  // Each fragment passes its own CRC8, but fragments in the wrong order no longer make a valid record.
  frames[1].id = 3;
  frames[2].id = 2;
  assembler.reset();
  for (const HmFrame &frame : frames) {
    assembler.add(frame);
  }
  uint8_t mixed[HM_MAX_PAYLOAD_SIZE];
  uint8_t mixed_len = 0;
  CHECK(assembler.assemble(mixed, sizeof(mixed), &mixed_len));
  CHECK(!hm_payload_crc_valid(mixed, mixed_len));
  uint8_t corrupt[HM_MAX_PAYLOAD_SIZE];
  memcpy(corrupt, payload, plen);
  corrupt[40] ^= 0x01;
  CHECK(!hm_payload_crc_valid(corrupt, plen));
  CHECK(!hm_payload_crc_valid(payload, 2));
  CHECK(!hm_payload_crc_valid(nullptr, plen));
  HmTelemetry t;
  CHECK(hm_parse_realtime_payload(HM_4CH_LAYOUT, payload, plen - 2, &t));
  CHECK_NEAR(t.ac_voltage, 236.8f);
  CHECK_NEAR(t.ac_frequency, 49.99f);
  CHECK_NEAR(t.ac_power, 15.2f);
  CHECK_NEAR(t.ac_current, 0.06f);
  CHECK_NEAR(t.reactive_power, 19.8f);
  CHECK_NEAR(t.power_factor, 0.611f);
  CHECK_NEAR(t.temperature, 27.1f);
  CHECK(t.event_code == 3);
  CHECK_NEAR(t.yield_today, 18.0f);
  CHECK(near(t.yield_total, 888.664f, 0.01f));
  CHECK_NEAR(t.channels[0].dc_voltage, 36.8f);
  CHECK_NEAR(t.channels[1].dc_voltage, 36.8f);  // shared with ch1
  CHECK_NEAR(t.channels[3].dc_voltage, 36.5f);  // shared with ch3
  const float dc_power =
      t.channels[0].dc_power + t.channels[1].dc_power + t.channels[2].dc_power + t.channels[3].dc_power;
  CHECK_NEAR(dc_power, 16.0f);
}

// The replies documented in OpenDTU's DevInfoParser.cpp, with their CRC16.
static void test_firmware_info() {
  uint8_t reply[16] = {0x27, 0x1C, 0x07, 0xE5, 0x04, 0x01, 0x07, 0x2D, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0xDF, 0xDD};
  CHECK(hm_payload_crc_valid(reply, 16));
  HmFirmwareInfo info;
  CHECK(hm_parse_firmware_info(reply, 14, &info));
  CHECK(info.version == 10012);
  CHECK(info.bootloader_version == 1);
  CHECK(info.build_year == 2021 && info.build_month == 10 && info.build_day == 25);
  CHECK(info.build_hour == 18 && info.build_minute == 37);

  CHECK(!hm_parse_firmware_info(reply, 13, &info));
  CHECK(!hm_parse_firmware_info(reply, 30, &info));  // a realtime record
  put16(reply, 4, 1325);                             // month 13
  CHECK(!hm_parse_firmware_info(reply, 14, &info));
  const uint8_t empty[14] = {};
  CHECK(!hm_parse_firmware_info(empty, 14, &info));
}

static void test_hardware_info() {
  uint8_t reply[16] = {0x27, 0x1C, 0x10, 0x12, 0x71, 0x01, 0x01, 0x00, 0x0A, 0x00, 0x20, 0x01, 0x00, 0x00, 0xE5, 0xF8};
  CHECK(hm_payload_crc_valid(reply, 16));
  HmHardwareInfo info;
  CHECK(hm_parse_hardware_info(reply, 14, &info));
  CHECK(info.part_number == 0x10127101);
  CHECK(info.version_major == 1 && info.version_minor == 0);

  CHECK(!hm_parse_hardware_info(reply, 13, &info));
  CHECK(!hm_parse_hardware_info(reply, 30, &info));
  put32(reply, 2, 124097);  // the placeholder
  CHECK(!hm_parse_hardware_info(reply, 14, &info));
}

static void test_hardware_model() {
  char model[HM_HARDWARE_MODEL_SIZE] = "untouched";
  CHECK(!hm_hardware_model(0x10999901, model));
  CHECK(strcmp(model, "untouched") == 0);
  // The last byte does not matter.
  CHECK(hm_hardware_model(0x10121000, model) && strcmp(model, "HM-1200-4T") == 0);
  CHECK(hm_hardware_model(0x101210FF, model) && strcmp(model, "HM-1200-4T") == 0);
  CHECK(hm_hardware_model(0x10127101, model) && strcmp(model, "HMS-2000-4T") == 0);
  CHECK(hm_hardware_model(0xF1012200, model) && strcmp(model, "HERF-1800") == 0);

  CHECK(hm_rated_power(0x10999901) == 0);
  CHECK(hm_rated_power(0x10121000) == 1200);
  CHECK(hm_rated_power(0x10023000) == 1500);  // MI-1500-4T Gen3
  CHECK(hm_rated_power(0x10207100) == 500);   // HMS-500-1T v2
  CHECK(hm_rated_power(0x10114100) == 800);   // HMS-800-2T-LV
  CHECK(hm_rated_power(0xF1012200) == 1800);  // HERF-1800
  CHECK(hm_rated_power(0x10101000) == 300);
  CHECK(hm_rated_power(0x10101015) == 210);  // limited to 70%
}

static void test_grid_profile_name() {
  char name[HM_GRID_PROFILE_NAME_SIZE] = "untouched";
  const uint8_t unknown[] = {0x0D, 0x99};
  CHECK(!hm_grid_profile_name(unknown, name) && strcmp(name, "untouched") == 0);
  const uint8_t european[] = {0x0A, 0x00};
  CHECK(hm_grid_profile_name(european, name) && strcmp(name, "EU - EN 50549-1:2019") == 0);
  const uint8_t french[] = {0x0D, 0x04};
  CHECK(hm_grid_profile_name(french, name) && strcmp(name, "FR - NF EN 50549-1:2019") == 0);
  const uint8_t swiss[] = {0x37, 0x00};  // the longest name
  CHECK(hm_grid_profile_name(swiss, name) && strcmp(name, "CH - NA/EEA-NE7 - CH 2020") == 0);
}

static void test_rf_info() {
  const uint64_t radio_id = hm_radio_id_from_serial(0x116182806989ULL);
  const HmPacket request = hm_build_rf_info_request(radio_id, 0x80123456);
  const uint8_t header[] = {0x06, 0x82, 0x80, 0x69, 0x89, 0x80, 0x12, 0x34, 0x56};
  CHECK(request.len == 10 && memcmp(request.data.data(), header, sizeof(header)) == 0);
  CHECK(request.data[9] == hm_crc8(header, sizeof(header)));

  uint8_t reply[] = {0x86, 0x82, 0x80, 0x69, 0x89, 0x80, 0x12, 0x34, 0x56, 0x02, 0x11, 0x61, 0x82,
                     0x80, 0x69, 0x89, 0x01, 0x02, 0x03, 0x04, 0x10, 0x2A, 0x00, 0xFF, 0x00};
  const uint8_t len = sizeof(reply);
  reply[len - 1] = hm_crc8(reply, len - 1);
  HmRfInfo info;
  CHECK(hm_parse_rf_info(reply, len, radio_id, &info));
  CHECK((info.hardware_version == std::array<uint8_t, 4>{0x01, 0x02, 0x03, 0x04}));
  CHECK((info.firmware_version == std::array<uint8_t, 4>{0x10, 0x2A, 0x00, 0xFF}));
  CHECK(!hm_parse_rf_info(reply, len, radio_id + 0x100, &info));
  reply[len - 1] ^= 1;
  CHECK(!hm_parse_rf_info(reply, len, radio_id, &info));
  // One byte short, and the 11-byte reply without versions.
  reply[len - 2] = hm_crc8(reply, len - 2);
  CHECK(!hm_parse_rf_info(reply, len - 1, radio_id, &info));
  reply[10] = hm_crc8(reply, 10);
  CHECK(!hm_parse_rf_info(reply, 11, radio_id, &info));
}

static void test_power_limit_record() {
  // OpenDTU's documented reply.
  uint8_t record[] = {0x00, 0x01, 0x03, 0xE8, 0x00, 0x00, 0x03, 0xE8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  float percent = -1.0f;
  CHECK(hm_parse_power_limit(record, sizeof(record), &percent) && percent == 100.0f);
  put16(record, 2, 705);
  CHECK(hm_parse_power_limit(record, sizeof(record), &percent) && percent == 70.5f);
  put16(record, 2, 1200);
  CHECK(hm_parse_power_limit(record, sizeof(record), &percent) && percent == 100.0f);
  percent = -1.0f;
  CHECK(!hm_parse_power_limit(record, sizeof(record) - 1, &percent) && percent == -1.0f);
}

static void test_last_alarm() {
  // From the Ahoy wiki: a start and two time calibrations. Then alarms: 308 at 09:34:22 from OpenDTU
  // #3218, and 147 with both PM flags, which has the highest number but is not the last entry.
  const uint8_t record[] = {0x00, 0x01,                                                               // header
                            0x80, 0x01, 0x00, 0x06, 0x16, 0x98, 0x16, 0x98, 0x00, 0x00, 0x00, 0x00,   // 1
                            0x80, 0x02, 0x00, 0x07, 0x4F, 0x16, 0x4F, 0x16, 0xFF, 0xFF, 0xFF, 0xDF,   // 2
                            0xB0, 0x93, 0x00, 0x0A, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00,   // 147
                            0x01, 0x34, 0x00, 0x09, 0x6A, 0x7E, 0xEB, 0x74, 0x04, 0xC5, 0x0A, 0xD1,   // 308
                            0x80, 0x02, 0x00, 0x0B, 0x5C, 0xC9, 0x5C, 0xC9, 0xFF, 0xFF, 0xF2, 0x61};  // 2
  uint16_t id = 99;
  CHECK(hm_parse_last_alarm(record, sizeof(record), &id) && id == 147);
  CHECK(hm_parse_last_alarm(record, 2 + 2 * 12, &id) && id == 0);
  CHECK(hm_parse_last_alarm(record, 2 + 3 * 12 - 1, &id) && id == 0);  // cut short
  CHECK(hm_parse_last_alarm(&record[24 + 12], 2 + 12, &id) && id == 308);
  CHECK(hm_parse_last_alarm(record, 2, &id) && id == 0);
  CHECK(!hm_parse_last_alarm(record, 1, &id));

  char text[HM_ALARM_TEXT_SIZE];
  const auto check_text = [&text](uint16_t alarm, const char *expected) {
    memset(text, 'x', sizeof(text));
    hm_alarm_text(alarm, text);
    CHECK(strcmp(text, expected) == 0);
  };
  check_text(1, "Inverter start");  // first
  check_text(2, "Time calibration");
  check_text(3, "EEPROM reading and writing error during operation");
  check_text(147, "Grid: Power grid outage");
  check_text(152, "Grid: Phase angle difference between two phases exceeded 5° >10 times");  // longest
  check_text(215, "PV-1: Input overvoltage");
  check_text(308, "INV overcurrent or overvoltage protection failure");
  check_text(126, "Software error code 126");
  check_text(309, "Hardware error code 309");
  check_text(314, "Hardware error code 314");
  check_text(3004, "Reset");  // last
  check_text(50, "Unknown alarm 50");
  check_text(4095, "Unknown alarm 4095");
}

int main() {
  test_dtu_serial();
  test_crc_vectors();
  test_radio_id_and_address();
  test_documented_requests();
  test_realtime_request_byte_order();
  test_power_limit_request();
  test_channel_change_request();
  test_packet_addressed_to_dtu();
  test_frame_parse_and_assembly();
  test_frame_limits();
  test_assembly_limits();
  test_assembler();
  test_dev_control_response();
  test_decode_1ch();
  test_decode_2ch();
  test_decode_4ch();
  test_decode_4ch_golden_capture();
  test_shared_layouts();
  test_decode_hms_1ch_v2();
  test_record_length();
  test_decode_hms_2ch();
  test_decode_hms_4ch();
  test_decode_herf_1ch();
  test_firmware_info();
  test_hardware_info();
  test_hardware_model();
  test_grid_profile_name();
  test_rf_info();
  test_power_limit_record();
  test_last_alarm();
  if (g_failures == 0) {
    std::printf("OK: all native protocol tests passed\n");
    return 0;
  }
  std::printf("%d native protocol assertion(s) failed\n", g_failures);
  return 1;
}
