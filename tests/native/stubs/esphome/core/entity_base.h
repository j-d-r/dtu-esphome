// Stub: ESPHome's null-safe publish.
#pragma once

#define PUBLISH_STATE(entity, ...) \
  do { \
    if ((entity) != nullptr) { \
      (entity)->publish_state(__VA_ARGS__); \
    } \
  } while (0)
