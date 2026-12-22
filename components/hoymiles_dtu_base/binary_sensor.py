import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import DEVICE_CLASS_POWER

from . import HoymilesInverter
from .const import CONF_INVERTER_ID, CONF_PRODUCING

CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_INVERTER_ID): cv.use_id(HoymilesInverter),
        # On while the inverter outputs AC power; off while it is idle or offline.
        cv.Optional(CONF_PRODUCING): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_POWER
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_INVERTER_ID])
    if producing := config.get(CONF_PRODUCING):
        sens = await binary_sensor.new_binary_sensor(producing)
        cg.add(parent.set_producing_binary_sensor(sens))
