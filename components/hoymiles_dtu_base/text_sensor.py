import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_STATUS,
    DEVICE_CLASS_TIMESTAMP,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from . import HoymilesDtuBase, HoymilesInverter
from .const import (
    CONF_BOOTLOADER_VERSION,
    CONF_DTU_ID,
    CONF_FIRMWARE_BUILD_DATE,
    CONF_FIRMWARE_VERSION,
    CONF_GRID_PROFILE,
    CONF_GRID_PROFILE_VERSION,
    CONF_HARDWARE_MODEL,
    CONF_HARDWARE_PART_NUMBER,
    CONF_HARDWARE_VERSION,
    CONF_INVERTER_ID,
    CONF_LAST_ALARM,
    CONF_LAST_RADIO_ERROR,
    CONF_LAST_RX_PAYLOAD,
    CONF_LAST_SEEN,
    CONF_RF_FIRMWARE_VERSION,
    CONF_RF_HARDWARE_VERSION,
)

# Text sensors by the id they need.
TEXT_SENSOR_TYPES = {
    CONF_INVERTER_ID: (
        CONF_STATUS,
        CONF_LAST_SEEN,
        CONF_LAST_ALARM,
        CONF_HARDWARE_MODEL,
        CONF_HARDWARE_PART_NUMBER,
        CONF_HARDWARE_VERSION,
        CONF_FIRMWARE_VERSION,
        CONF_FIRMWARE_BUILD_DATE,
        CONF_BOOTLOADER_VERSION,
        CONF_RF_HARDWARE_VERSION,
        CONF_RF_FIRMWARE_VERSION,
        CONF_GRID_PROFILE,
        CONF_GRID_PROFILE_VERSION,
    ),
    CONF_DTU_ID: (CONF_LAST_RX_PAYLOAD, CONF_LAST_RADIO_ERROR),
}

TEXT_SENSOR_SCHEMA = text_sensor.text_sensor_schema(
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC
)
TEXT_SENSOR_SCHEMAS = {
    CONF_LAST_SEEN: text_sensor.text_sensor_schema(
        device_class=DEVICE_CLASS_TIMESTAMP, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
    ),
}


def validate_text_sensor_config(config):
    for id_key, keys in TEXT_SENSOR_TYPES.items():
        for key in keys:
            if key in config and id_key not in config:
                raise cv.Invalid(f"{key} requires {id_key}")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Optional(CONF_INVERTER_ID): cv.use_id(HoymilesInverter),
            cv.Optional(CONF_DTU_ID): cv.use_id(HoymilesDtuBase),
            **{
                cv.Optional(key): TEXT_SENSOR_SCHEMAS.get(key, TEXT_SENSOR_SCHEMA)
                for keys in TEXT_SENSOR_TYPES.values()
                for key in keys
            },
        }
    ),
    cv.has_at_least_one_key(CONF_INVERTER_ID, CONF_DTU_ID),
    validate_text_sensor_config,
)


async def to_code(config):
    for id_key, keys in TEXT_SENSOR_TYPES.items():
        if id_key not in config:
            continue
        parent = await cg.get_variable(config[id_key])
        for key in keys:
            if key not in config:
                continue
            if key == CONF_LAST_ALARM:
                # The alarm texts take about 3 KB of flash.
                cg.add_define("USE_HOYMILES_LAST_ALARM")
            sens = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(parent, f"set_{key}_text_sensor")(sens))
