import esphome.codegen as cg
from esphome.components import output
import esphome.config_validation as cv
from esphome.const import CONF_ID

from . import HoymilesInverter
from .const import CONF_INVERTER_ID, CONF_POWER_LIMIT

CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_INVERTER_ID): cv.use_id(HoymilesInverter),
        cv.Required(CONF_POWER_LIMIT): output.FLOAT_OUTPUT_SCHEMA.extend(
            {cv.Required(CONF_ID): cv.declare_id(output.ApplyFloatOutput)}
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_INVERTER_ID])
    # Never persistent: a controller writes far too often for the inverter's flash.
    await output.sub_float_outputs(config, parent=parent)(
        CONF_POWER_LIMIT, None, apply="set_power_limit(state * 100.0f, false)"
    )
