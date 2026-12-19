from esphome import pins
import esphome.codegen as cg
from esphome.components import spi
from esphome.components.hoymiles_dtu_base import (
    BASE_SCHEMA,
    NRF24,
    HoymilesDtuBase,
    final_validate_time_source,
    hoymiles_dtu_ns,
    register_hub,
    validate_inverter_models,
)
import esphome.config_validation as cv
from esphome.const import CONF_ID

# DTU hub for HM-series inverters on an nRF24L01+ (2.4 GHz): an ESPHome SPI device plus
# CE and an optional IRQ line. Everything radio-independent is in hoymiles_dtu_base.
CODEOWNERS = ["@j-d-r"]  # Based on @swifty99 work
DEPENDENCIES = ["spi"]
AUTO_LOAD = ["hoymiles_dtu_base"]

CONF_CE_PIN = "ce_pin"
CONF_IRQ_PIN = "irq_pin"
CONF_PA_LEVEL = "pa_level"

HoymilesDtuRf24 = hoymiles_dtu_ns.class_("HoymilesDtuRf24", HoymilesDtuBase)
HmPaLevel = hoymiles_dtu_ns.enum("HmPaLevel")

PA_LEVEL_OPTIONS = {
    "min": HmPaLevel.PA_MIN,
    "low": HmPaLevel.PA_LOW,
    "high": HmPaLevel.PA_HIGH,
    "max": HmPaLevel.PA_MAX,
}

# nRF24L01+ radio (HM models): ESPHome SPI bus plus CE and an optional IRQ line.
_HUB_SCHEMA = BASE_SCHEMA.extend(
    {
        cv.GenerateID(): cv.declare_id(HoymilesDtuRf24),
        cv.Required(CONF_CE_PIN): pins.gpio_output_pin_schema,
        cv.Optional(CONF_IRQ_PIN): pins.gpio_input_pin_schema,
        cv.Optional(CONF_PA_LEVEL, default="low"): cv.enum(
            PA_LEVEL_OPTIONS, lower=True
        ),
    }
).extend(
    spi.spi_device_schema(
        cs_pin_required=True, default_data_rate="1MHz", default_mode="MODE0"
    )
)

CONFIG_SCHEMA = cv.All(
    _HUB_SCHEMA,
    validate_inverter_models(NRF24),
)

FINAL_VALIDATE_SCHEMA = cv.All(
    spi.final_validate_device_schema(
        "hoymiles_dtu_rf24", require_miso=True, require_mosi=True
    ),
    final_validate_time_source,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await register_hub(var, config)
    # The hub owns the radio driver (Nrf24l01), which is the actual SPI device.
    await spi.register_spi_device(var.get_radio(), config)

    ce_pin = await cg.gpio_pin_expression(config[CONF_CE_PIN])
    cg.add(var.set_ce_pin(ce_pin))
    if irq_pin_config := config.get(CONF_IRQ_PIN):
        irq_pin = await cg.gpio_pin_expression(irq_pin_config)
        cg.add(var.set_irq_pin(irq_pin))
    cg.add(var.set_pa_level(config[CONF_PA_LEVEL]))
