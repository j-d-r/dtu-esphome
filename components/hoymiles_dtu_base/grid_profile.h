#pragma once

#include "protocol.h"

namespace esphome::hoymiles_dtu {

// The grid profile (HM_GRID_PROFILE): the grid code the inverter follows, as a name, a version and
// sections of limits. A record is the profile id, its version, then per section an id, a version and
// 16-bit values. Which values a section has depends on its version, so an unknown one ends the reading.

static constexpr size_t HM_GRID_PROFILE_NAME_SIZE = 32;  // these sizes include the terminator
static constexpr size_t HM_GRID_PROFILE_VERSION_SIZE = sizeof("15.15.255");
static constexpr size_t HM_GRID_SECTION_NAME_SIZE = 32;

struct HmGridProfileItem {
  char name[42];
  char unit[10];    // "bool" for a function that is on (1) or off (0)
  uint8_t divider;  // 1, 10 or 100
};

// `len` excludes the CRC16. False for a record without any section or without a profile.
bool hm_grid_profile_valid(const uint8_t *record, uint8_t len);
// The next two take a valid record. False if the profile is not known.
bool hm_grid_profile_name(const uint8_t *record, char (&name)[HM_GRID_PROFILE_NAME_SIZE]);
void hm_grid_profile_version(const uint8_t *record, char (&version)[HM_GRID_PROFILE_VERSION_SIZE]);

// Walks through a valid record, which must outlive the reader.
class HmGridProfileReader final {
 public:
  HmGridProfileReader() = default;
  HmGridProfileReader(const uint8_t *record, uint8_t len) : record_(record), len_(len), pos_(4) {}

  // False at the end of the record, or at a section that is not known or incomplete.
  bool next_section(char (&name)[HM_GRID_SECTION_NAME_SIZE]);
  // Read all items of a section before the next section. False after the last one.
  bool next_item(HmGridProfileItem *item, int16_t *value);
  // Bytes not read yet: after the last section, those that could not be decoded.
  uint8_t remaining() const { return this->len_ - this->pos_; }

 protected:
  const uint8_t *record_{nullptr};
  uint8_t len_{0};
  uint8_t pos_{0};
  uint8_t value_index_{0};
  uint8_t values_left_{0};
};

}  // namespace esphome::hoymiles_dtu
