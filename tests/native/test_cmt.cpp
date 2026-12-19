// Native test of the CMT2300A driver's frequency table (cmt2300a.cpp). The rest of the driver talks to
// the chip and is only linked. Run via `pytest tests/unit/test_native_cmt.py`.

#include "esphome/components/hoymiles_dtu_cmt/cmt2300a.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cstdint>
#include <cstdio>

using namespace esphome::hoymiles_dtu;

namespace esphome {
uint32_t millis() { return 0; }
void delay(uint32_t) {}
void delayMicroseconds(uint32_t) {}
void test_log(char, const char *, ...) {}
}  // namespace esphome

static int g_failures = 0;

#define CHECK_EQ(actual, expected) \
  do { \
    const unsigned long a_ = (actual); \
    const unsigned long e_ = (expected); \
    if (a_ != e_) { \
      std::printf("FAIL %s:%d: %s is %lu, expected %lu\n", __FILE__, __LINE__, #actual, a_, e_); \
      g_failures++; \
    } \
  } while (0)

static constexpr uint8_t NO_CHANNEL = 0xFF;

// Per OpenDTU HoymilesRadio_CMT.cpp; the channels are the ones in docs/hoymiles-protocol.md.
static void test_regions() {
  const struct {
    HmCmtRegion region;
    uint32_t base, work, boot;
    uint8_t work_channel, boot_channel;
  } cases[] = {
      {HM_REGION_EU, 860000000, 865000000, 868000000, 20, 32},
      {HM_REGION_US, 900000000, 918000000, 915000000, 72, 60},
      {HM_REGION_BRAZIL, 900000000, 918000000, 915000000, 72, 60},
  };
  for (const auto &c : cases) {
    CHECK_EQ(Cmt2300a::base_frequency_hz(c.region), c.base);
    CHECK_EQ(Cmt2300a::work_frequency_hz(c.region), c.work);
    CHECK_EQ(Cmt2300a::boot_frequency_hz(c.region), c.boot);
    CHECK_EQ(Cmt2300a::channel_from_frequency(c.region, c.work), c.work_channel);
    CHECK_EQ(Cmt2300a::channel_from_frequency(c.region, c.boot), c.boot_channel);
  }
}

static void test_channel_limits() {
  CHECK_EQ(Cmt2300a::channel_from_frequency(HM_REGION_EU, 860250000), 1);
  CHECK_EQ(Cmt2300a::channel_from_frequency(HM_REGION_EU, 923500000), 254);
  CHECK_EQ(Cmt2300a::channel_from_frequency(HM_REGION_EU, 860000000), NO_CHANNEL);  // channel 0
  CHECK_EQ(Cmt2300a::channel_from_frequency(HM_REGION_EU, 859750000), NO_CHANNEL);  // below the base
  CHECK_EQ(Cmt2300a::channel_from_frequency(HM_REGION_EU, 924000000), NO_CHANNEL);  // would be 256
  CHECK_EQ(Cmt2300a::channel_from_frequency(HM_REGION_EU, 865100000), NO_CHANNEL);  // between channels
}

int main() {
  test_regions();
  test_channel_limits();
  if (g_failures == 0) {
    std::printf("OK: all native CMT2300A tests passed\n");
    return 0;
  }
  std::printf("%d native CMT2300A assertion(s) failed\n", g_failures);
  return 1;
}
