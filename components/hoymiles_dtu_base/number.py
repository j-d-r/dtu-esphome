import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import UNIT_PERCENT

from . import HoymilesInverter
from .const import CONF_INVERTER_ID, CONF_PERSISTENT, CONF_POWER_LIMIT

CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_INVERTER_ID): cv.use_id(HoymilesInverter),
        cv.Optional(CONF_POWER_LIMIT): number.number_schema(
            number.ApplyNumber, unit_of_measurement=UNIT_PERCENT
        ).extend(
            {
                # Unlike the action's default: a slider or an automation may change it often.
                cv.Optional(CONF_PERSISTENT, default=False): cv.boolean,
            }
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_INVERTER_ID])
    if power_limit := config.get(CONF_POWER_LIMIT):
        persistent = "true" if power_limit[CONF_PERSISTENT] else "false"
        # No publish=: the inverter publishes the limit once it is confirmed.
        await number.sub_numbers(config, parent=parent)(
            CONF_POWER_LIMIT,
            parent.set_power_limit_number,
            min_value=0,
            max_value=100,
            step=1,
            apply=f"set_power_limit(value, {persistent})",
        )
