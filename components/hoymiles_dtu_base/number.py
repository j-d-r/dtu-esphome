import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEVICE_CLASS,
    CONF_UNIT_OF_MEASUREMENT,
    DEVICE_CLASS_POWER,
    UNIT_PERCENT,
    UNIT_WATT,
)

from . import HoymilesInverter
from .const import (
    CONF_INVERTER_ID,
    CONF_PERSISTENT,
    CONF_POWER_LIMIT,
    CONF_POWER_LIMIT_IN_WATT,
    CONF_RATED_POWER,
)


def _set_unit(config):
    config = config.copy()
    if not config[CONF_POWER_LIMIT_IN_WATT]:
        config.setdefault(CONF_UNIT_OF_MEASUREMENT, UNIT_PERCENT)
        return config
    if config[CONF_RATED_POWER] == 0:
        raise cv.Invalid(
            f"'{CONF_RATED_POWER}' is required with '{CONF_POWER_LIMIT_IN_WATT}'",
            path=[CONF_RATED_POWER],
        )
    config.setdefault(CONF_UNIT_OF_MEASUREMENT, UNIT_WATT)
    config.setdefault(CONF_DEVICE_CLASS, DEVICE_CLASS_POWER)
    return config


CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_INVERTER_ID): cv.use_id(HoymilesInverter),
        cv.Optional(CONF_POWER_LIMIT): cv.All(
            number.number_schema(number.ApplyNumber).extend(
                {
                    # Unlike the action's default: a slider or an automation may change it often.
                    cv.Optional(CONF_PERSISTENT, default=False): cv.boolean,
                    cv.Optional(CONF_POWER_LIMIT_IN_WATT, default=False): cv.boolean,
                    # The inverter only reports its limit in percent of this. The serial does not
                    # tell it. Limits go on air in tenths of a watt, in 16 bits. 0 if not given.
                    cv.Optional(CONF_RATED_POWER, default=0): cv.int_range(
                        min=0, max=6500
                    ),
                }
            ),
            _set_unit,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_INVERTER_ID])
    numbers = number.sub_numbers(config, parent=parent)
    if power_limit := config.get(CONF_POWER_LIMIT):
        persistent = "true" if power_limit[CONF_PERSISTENT] else "false"
        max_value = 100
        setter = "set_power_limit"
        if power_limit[CONF_POWER_LIMIT_IN_WATT]:
            max_value = power_limit[CONF_RATED_POWER]
            setter = "set_power_limit_in_watts"
            cg.add(parent.set_rated_power(max_value))
        # No publish=: the inverter publishes the limit once it is confirmed.
        await numbers(
            CONF_POWER_LIMIT,
            parent.set_power_limit_number,
            min_value=0,
            max_value=max_value,
            step=1,
            apply=f"{setter}(value, {persistent})",
        )
