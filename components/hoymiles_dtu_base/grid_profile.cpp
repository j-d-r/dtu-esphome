#include "grid_profile.h"

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#include <cstring>

namespace esphome::hoymiles_dtu {

struct ProfileName {
  uint16_t id;
  char name[HM_GRID_PROFILE_NAME_SIZE];
};

struct SectionName {
  char name[HM_GRID_SECTION_NAME_SIZE];
};

struct SectionValue {
  uint8_t section;
  uint8_t version;
  uint8_t item;
};

// The tables are from OpenDTU's GridProfileParser.cpp, with typos in the names corrected.
static const ProfileName PROFILE_NAMES[] PROGMEM = {
    {0x0200, "US - NA_IEEE1547_240V"},
    {0x0300, "DE - DE_VDE4105_2018"},
    {0x0301, "DE - DE_VDE4105_2011"},
    {0x0a00, "XX - EN 50549-1:2019"},
    {0x0c00, "AT - AT_TOR_Erzeuger_default"},
    {0x0d04, "XX - NF_EN_50549-1:2019"},
    {0x1000, "ES - ES_RD1699"},
    {0x1200, "PL - EU_EN50438"},
    {0x2900, "NL - NL_NEN-EN50549-1_2019"},
    {0x3700, "CH - CH_NA EEA-NE7-CH2020"},
};

// By section id / 0x10.
static const SectionName SECTION_NAMES[] PROGMEM = {
    {"Voltage (H/LVRT)"},
    {"Frequency (H/LFRT)"},
    {"Island Detection (ID)"},
    {"Reconnection (RT)"},
    {"Ramp Rates (RR)"},
    {"Frequency Watt (FW)"},
    {"Volt Watt (VW)"},
    {"Active Power Control (APC)"},
    {"Volt Var (VV)"},
    {"Specified Power Factor (SPF)"},
    {"Reactive Power Control (RPC)"},
    {"Watt Power Factor (WPF)"},
};
static constexpr uint8_t SECTION_COUNT = sizeof(SECTION_NAMES) / sizeof(SECTION_NAMES[0]);

// By item id - 1; the last one stands for item 0xFF.
static const HmGridProfileItem ITEMS[] PROGMEM = {
    {"Nominal Voltage (NV)", "V", 10},
    {"Low Voltage 1 (LV1)", "V", 10},
    {"LV1 Maximum Trip Time (MTT)", "s", 10},
    {"High Voltage 1 (HV1)", "V", 10},
    {"HV1 Maximum Trip Time (MTT)", "s", 10},
    {"Low Voltage 2 (LV2)", "V", 10},
    {"LV2 Maximum Trip Time (MTT)", "s", 100},
    {"High Voltage 2 (HV2)", "V", 10},
    {"HV2 Maximum Trip Time (MTT)", "s", 100},
    {"10mins Average High Voltage (AHV)", "V", 10},
    {"High Voltage 3 (HV3)", "V", 10},
    {"HV3 Maximum Trip Time (MTT)", "s", 100},
    {"Nominal Frequency", "Hz", 100},
    {"Low Frequency 1 (LF1)", "Hz", 100},
    {"LF1 Maximum Trip Time (MTT)", "s", 10},
    {"High Frequency 1 (HF1)", "Hz", 100},
    {"HF1 Maximum Trip Time (MTT)", "s", 10},
    {"Low Frequency 2 (LF2)", "Hz", 100},
    {"LF2 Maximum Trip Time (MTT)", "s", 10},
    {"High Frequency 2 (HF2)", "Hz", 100},
    {"HF2 Maximum Trip Time (MTT)", "s", 10},
    {"ID Function Activated", "bool", 1},
    {"Reconnect Time (RT)", "s", 10},
    {"Reconnect High Voltage (RHV)", "V", 10},
    {"Reconnect Low Voltage (RLV)", "V", 10},
    {"Reconnect High Frequency (RHF)", "Hz", 100},
    {"Reconnect Low Frequency (RLF)", "Hz", 100},
    {"Normal Ramp up Rate (RUR_NM)", "Rated%/s", 100},
    {"Soft Start Ramp up Rate (RUR_SS)", "Rated%/s", 100},
    {"FW Function Activated", "bool", 1},
    {"Start of Frequency Watt Droop (Fstart)", "Hz", 100},
    {"FW Droop Slope (Kpower_Freq)", "Pn%/Hz", 10},
    {"Recovery Ramp Rate (RRR)", "Pn%/s", 100},
    {"Recovery High Frequency (RVHF)", "Hz", 10},
    {"Recovery Low Frequency (RVLF)", "Hz", 100},
    {"VW Function Activated", "bool", 1},
    {"Start of Voltage Watt Droop (Vstart)", "V", 10},
    {"End of Voltage Watt Droop (Vend)", "V", 10},
    {"Droop Slope (Kpower_Volt)", "Pn%/V", 100},
    {"APC Function Activated", "bool", 1},
    {"Power Ramp Rate (PRR)", "Pn%/s", 100},
    {"VV Function Activated", "bool", 1},
    {"Voltage Set Point V1", "V", 10},
    {"Reactive Set Point Q1", "%Pn", 10},
    {"Voltage Set Point V2", "V", 10},
    {"Voltage Set Point V3", "V", 10},
    {"Voltage Set Point V4", "V", 10},
    {"Reactive Set Point Q4", "%Pn", 10},
    {"VV Setting Time (Tr)", "s", 10},
    {"SPF Function Activated", "bool", 1},
    {"Power Factor (PF)", "", 100},
    {"RPC Function Activated", "bool", 1},
    {"Reactive Power (VAR)", "%Sn", 1},
    {"WPF Function Activated", "bool", 1},
    {"Start of Power of WPF (Pstart)", "%Pn", 10},
    {"Power Factor at Rated Power (PFRP)", "", 100},
    {"Low Voltage 3 (LV3)", "V", 10},
    {"LV3 Maximum Trip Time (MTT)", "s", 100},
    {"Momentary Cessation Low Voltage", "V", 10},
    {"Momentary Cessation High Voltage", "V", 10},
    {"FW Settling Time (Tr)", "s", 10},
    {"LF2 Maximum Trip Time (MTT)", "s", 100},
    {"HF2 Maximum Trip Time (MTT)", "s", 100},
    {"Short Interruption Reconnect Time (SRT)", "s", 10},
    {"Short Interruption Time (SIT)", "s", 10},
    {"Unknown Value", "", 1},
};
static constexpr uint8_t ITEM_COUNT = sizeof(ITEMS) / sizeof(ITEMS[0]);

// The values of each version of a section, in record order.
static const SectionValue SECTION_VALUES[] PROGMEM = {
    {0x00, 0x00, 0x01}, {0x00, 0x00, 0x02}, {0x00, 0x00, 0x03}, {0x00, 0x00, 0x04}, {0x00, 0x00, 0x05},
    {0x00, 0x01, 0x01}, {0x00, 0x01, 0x02}, {0x00, 0x01, 0x03}, {0x00, 0x01, 0x04}, {0x00, 0x01, 0x05},
    {0x00, 0x01, 0x08}, {0x00, 0x01, 0x09}, {0x00, 0x02, 0x01}, {0x00, 0x02, 0x02}, {0x00, 0x02, 0x03},
    {0x00, 0x02, 0x04}, {0x00, 0x02, 0x05}, {0x00, 0x02, 0x06}, {0x00, 0x02, 0x07}, {0x00, 0x03, 0x01},
    {0x00, 0x03, 0x02}, {0x00, 0x03, 0x03}, {0x00, 0x03, 0x05}, {0x00, 0x03, 0x06}, {0x00, 0x03, 0x07},
    {0x00, 0x03, 0x08}, {0x00, 0x03, 0x09}, {0x00, 0x08, 0x01}, {0x00, 0x08, 0x02}, {0x00, 0x08, 0x03},
    {0x00, 0x08, 0x04}, {0x00, 0x08, 0x05}, {0x00, 0x08, 0xff}, {0x00, 0x0a, 0x01}, {0x00, 0x0a, 0x02},
    {0x00, 0x0a, 0x03}, {0x00, 0x0a, 0x04}, {0x00, 0x0a, 0x05}, {0x00, 0x0a, 0x06}, {0x00, 0x0a, 0x07},
    {0x00, 0x0a, 0x0a}, {0x00, 0x0b, 0x01}, {0x00, 0x0b, 0x02}, {0x00, 0x0b, 0x03}, {0x00, 0x0b, 0x04},
    {0x00, 0x0b, 0x05}, {0x00, 0x0b, 0x06}, {0x00, 0x0b, 0x07}, {0x00, 0x0b, 0x08}, {0x00, 0x0b, 0x09},
    {0x00, 0x0b, 0x0a}, {0x00, 0x0c, 0x01}, {0x00, 0x0c, 0x02}, {0x00, 0x0c, 0x03}, {0x00, 0x0c, 0x04},
    {0x00, 0x0c, 0x05}, {0x00, 0x0c, 0x06}, {0x00, 0x0c, 0x07}, {0x00, 0x0c, 0x08}, {0x00, 0x0c, 0x09},
    {0x00, 0x0c, 0x0b}, {0x00, 0x0c, 0x0c}, {0x00, 0x0c, 0x0a}, {0x00, 0x35, 0x01}, {0x00, 0x35, 0x02},
    {0x00, 0x35, 0x03}, {0x00, 0x35, 0x04}, {0x00, 0x35, 0x05}, {0x00, 0x35, 0x06}, {0x00, 0x35, 0x07},
    {0x00, 0x35, 0x08}, {0x00, 0x35, 0x09}, {0x00, 0x35, 0x39}, {0x00, 0x35, 0x3a}, {0x00, 0x35, 0x3b},
    {0x00, 0x35, 0x3c}, {0x10, 0x00, 0x0d}, {0x10, 0x00, 0x0e}, {0x10, 0x00, 0x0f}, {0x10, 0x00, 0x10},
    {0x10, 0x00, 0x11}, {0x10, 0x03, 0x0d}, {0x10, 0x03, 0x0e}, {0x10, 0x03, 0x0f}, {0x10, 0x03, 0x10},
    {0x10, 0x03, 0x11}, {0x10, 0x03, 0x12}, {0x10, 0x03, 0x3e}, {0x10, 0x03, 0x14}, {0x10, 0x03, 0x3f},
    {0x20, 0x00, 0x16}, {0x30, 0x03, 0x17}, {0x30, 0x03, 0x18}, {0x30, 0x03, 0x19}, {0x30, 0x03, 0x1a},
    {0x30, 0x03, 0x1b}, {0x30, 0x07, 0x17}, {0x30, 0x07, 0x18}, {0x30, 0x07, 0x19}, {0x30, 0x07, 0x1a},
    {0x30, 0x07, 0x1b}, {0x30, 0x07, 0x40}, {0x30, 0x07, 0x41}, {0x40, 0x00, 0x1c}, {0x40, 0x00, 0x1d},
    {0x50, 0x00, 0x1e}, {0x50, 0x00, 0x1f}, {0x50, 0x00, 0x20}, {0x50, 0x00, 0x21}, {0x50, 0x01, 0x1e},
    {0x50, 0x01, 0x1f}, {0x50, 0x01, 0x20}, {0x50, 0x01, 0x21}, {0x50, 0x01, 0x22}, {0x50, 0x08, 0x1e},
    {0x50, 0x08, 0x1f}, {0x50, 0x08, 0x20}, {0x50, 0x08, 0x21}, {0x50, 0x08, 0x22}, {0x50, 0x08, 0x23},
    {0x50, 0x11, 0x1e}, {0x50, 0x11, 0x1f}, {0x50, 0x11, 0x20}, {0x50, 0x11, 0x21}, {0x50, 0x11, 0x3d},
    {0x60, 0x00, 0x24}, {0x60, 0x00, 0x25}, {0x60, 0x00, 0x26}, {0x60, 0x00, 0x27}, {0x60, 0x04, 0x24},
    {0x60, 0x04, 0x25}, {0x60, 0x04, 0x26}, {0x60, 0x04, 0x27}, {0x70, 0x00, 0x28}, {0x70, 0x02, 0x28},
    {0x70, 0x02, 0x29}, {0x80, 0x00, 0x2a}, {0x80, 0x00, 0x2b}, {0x80, 0x00, 0x2c}, {0x80, 0x00, 0x2d},
    {0x80, 0x00, 0x2e}, {0x80, 0x00, 0x2f}, {0x80, 0x00, 0x30}, {0x80, 0x01, 0x2a}, {0x80, 0x01, 0x2b},
    {0x80, 0x01, 0x2c}, {0x80, 0x01, 0x2d}, {0x80, 0x01, 0x2e}, {0x80, 0x01, 0x2f}, {0x80, 0x01, 0x30},
    {0x80, 0x01, 0x31}, {0x90, 0x00, 0x32}, {0x90, 0x00, 0x33}, {0xa0, 0x02, 0x34}, {0xa0, 0x02, 0x35},
    {0xb0, 0x00, 0x36}, {0xb0, 0x00, 0x37}, {0xb0, 0x00, 0x38},
};
static constexpr uint8_t SECTION_VALUE_COUNT = sizeof(SECTION_VALUES) / sizeof(SECTION_VALUES[0]);

template<typename T> static T load(const T &entry) {
  T copy;
  progmem_memcpy(&copy, &entry, sizeof(copy));
  return copy;
}

bool hm_grid_profile_valid(const uint8_t *record, uint8_t len) {
  return record != nullptr && len > 6 && encode_value<uint32_t>(record) != 0;
}

bool hm_grid_profile_name(const uint8_t *record, char (&name)[HM_GRID_PROFILE_NAME_SIZE]) {
  const uint16_t id = encode_value<uint16_t>(record);
  for (const ProfileName &entry : PROFILE_NAMES) {
    const ProfileName candidate = load(entry);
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

bool HmGridProfileReader::next_section(char (&name)[HM_GRID_SECTION_NAME_SIZE]) {
  if (this->remaining() < 2) {
    return false;
  }
  const uint8_t section = this->record_[this->pos_];
  const uint8_t version = this->record_[this->pos_ + 1];
  uint8_t first = 0;
  uint8_t count = 0;
  for (uint8_t i = 0; i < SECTION_VALUE_COUNT; i++) {
    const SectionValue value = load(SECTION_VALUES[i]);
    if (value.section == section && value.version == version) {
      if (count == 0) {
        first = i;
      }
      count++;
    }
  }
  if (count == 0 || section / 0x10 >= SECTION_COUNT || this->remaining() < 2 + 2 * count) {
    return false;
  }
  const SectionName section_name = load(SECTION_NAMES[section / 0x10]);
  memcpy(name, section_name.name, sizeof(section_name.name));
  this->pos_ += 2;
  this->value_index_ = first;
  this->values_left_ = count;
  return true;
}

bool HmGridProfileReader::next_item(HmGridProfileItem *item, int16_t *value) {
  if (this->values_left_ == 0) {
    return false;
  }
  const uint8_t id = load(SECTION_VALUES[this->value_index_]).item;
  *item = load(ITEMS[id < ITEM_COUNT ? id - 1 : ITEM_COUNT - 1]);
  *value = encode_value<int16_t>(&this->record_[this->pos_]);
  this->pos_ += 2;
  this->value_index_++;
  this->values_left_--;
  return true;
}

}  // namespace esphome::hoymiles_dtu
