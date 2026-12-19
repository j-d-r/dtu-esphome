// Minimal stub of the Pico SDK's board ID for the RP2 branch of hm_generate_dtu_serial; the test
// provides the definition.
#pragma once

#include <cstdint>

struct pico_unique_board_id_t {
  uint8_t id[8];
};

void pico_get_unique_board_id(pico_unique_board_id_t *id_out);
