import string
from typing import NamedTuple

from esphome import automation
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_TIME
from esphome.cpp_generator import MockObj
import esphome.final_validate as fv

from .const import (
    CONF_INVERTERS,
    CONF_MODEL,
    CONF_PERCENT,
    CONF_PERSISTENT,
    CONF_POLL_WITHOUT_TIME,
    CONF_SERIAL,
)

# Radio-independent half of the Hoymiles DTU: inverter bookkeeping, request building,
# fragment assembly, decoding, publishing and the power-limit queue. It has no YAML
# block of its own - the radio components (hoymiles_dtu_rf24 for HM, hoymiles_dtu_cmt
# for HMS) auto-load it and build their hub on top of HoymilesDtuBase. The `sensor`
# and `text_sensor` platforms live here, so they work with either radio.
CODEOWNERS = ["@j-d-r"]  # Based on @swifty99 work
AUTO_LOAD = ["sensor", "text_sensor"]

hoymiles_dtu_ns = cg.esphome_ns.namespace("hoymiles_dtu")
HoymilesDtuBase = hoymiles_dtu_ns.class_("HoymilesDtuBase", cg.PollingComponent)
HoymilesDtuInverter = hoymiles_dtu_ns.class_("HoymilesDtuInverter")

# Radios, with the hub component of each.
NRF24 = "nrf24"
CMT = "cmt2300a"
RADIOS = {
    NRF24: "hoymiles_dtu_rf24",
    CMT: "hoymiles_dtu_cmt",
}
# The radio hub components whose `inverters:` lists define the inverters.
HUB_DOMAINS = tuple(RADIOS.values())


class Family(NamedTuple):
    """A hardware family: its models share one record layout."""

    kind: str  # HM, HERF or HMS
    models: str  # model numbers, e.g. 300/350/400
    channels: int  # DC inputs
    prefixes: tuple[str, ...]  # serial prefixes, as printed (first 4 hex digits)
    version: str = ""  # hardware version, e.g. v2

    @property
    def name(self) -> str:
        """e.g. HM 300/350/400, HMS 450/500 v2."""
        return f"{self.kind} {self.models} {self.version}".rstrip()

    @property
    def radio(self) -> str:
        return CMT if self.kind == "HMS" else NRF24

    @property
    def layout(self) -> MockObj:
        """Its HmModelLayout in protocol.cpp, e.g. HMS_V2_1CH_LAYOUT."""
        version = f"_{self.version.upper()}" if self.version else ""
        return getattr(
            hoymiles_dtu_ns, f"{self.kind}{version}_{self.channels}CH_LAYOUT"
        )


# Every supported family. Serial prefixes from OpenDTU (isValidSerial of each model class)
# and Ahoy (hmSystem.h).
FAMILIES = (
    Family("HM", "300/350/400", 1, ("1022", "1121", "1122")),
    Family("HM", "600/700/800", 2, ("1042", "1141", "1142")),
    Family("HM", "1000/1200/1500", 4, ("1062", "1161", "1162")),
    Family("HERF", "300", 1, ("2841",)),
    Family("HERF", "600/800", 2, ("2821",)),
    Family("HERF", "1600/1800", 4, ("2801",)),
    Family("HMS", "300/350/400/450/500", 1, ("1124",)),
    Family("HMS", "450/500", 1, ("1125", "1400"), "v2"),
    Family("HMS", "600/700/800/900/1000", 2, ("1143", "1144", "1146", "114A", "1410")),
    Family("HMS", "1600/1800/2000", 4, ("1164", "1166", "1420", "1421")),
)
FAMILY_BY_PREFIX = {prefix: family for family in FAMILIES for prefix in family.prefixes}


def serial_prefix(serial: int) -> str:
    return f"{serial >> 32:04X}"


def inverter_family(inverter) -> Family:
    """Family of a validated inverter config, from its serial."""
    return FAMILY_BY_PREFIX[serial_prefix(inverter[CONF_SERIAL])]


def find_inverter(full_config, inverter_id):
    """Validated config of the inverter with this id, or None."""
    for domain in HUB_DOMAINS:
        hub = full_config.get(domain)
        if hub is None:
            continue
        for inverter in hub.get(CONF_INVERTERS, []):
            if inverter[CONF_ID].id == inverter_id.id:
                return inverter
    return None


def parse_serial(text: str) -> int:
    """Printed inverter serial (12 hex digits, e.g. "116182806989") -> its value.

    The printed digits are hexadecimal: they are the serial's bytes as they go on air,
    and some models print letters (e.g. HMS prefix 114A). Parsing them as a decimal
    number would compute the wrong radio address.
    """
    if not isinstance(text, str):
        raise ValueError("serial must be a string")
    text = text.strip()
    if len(text) != 12 or not all(c in string.hexdigits for c in text):
        raise ValueError("serial must be exactly 12 hexadecimal digits")
    return int(text, 16)


def validate_serial(value):
    # Hoymiles serials are hexadecimal: the printed digits map directly to the
    # radio-address bytes (exactly like Ahoy, which parses them as base-16). Only
    # accept a string: unquoted, YAML reads an all-digit serial as a decimal number.
    if not isinstance(value, str):
        raise cv.Invalid(
            f'serial must be a quoted string, e.g. serial: "{value}" - unquoted, '
            "YAML reads it as a decimal number"
        )
    try:
        serial = parse_serial(value)
    except ValueError as err:
        raise cv.Invalid(str(err)) from err
    # The prefix selects the record layout, and a wrong one decodes to plausible nonsense.
    prefix = serial_prefix(serial)
    if prefix not in FAMILY_BY_PREFIX:
        raise cv.Invalid(
            f"no supported inverter has a serial starting with {prefix}: check the label"
        )
    return serial


def _default_model(config):
    # Empty counts as not set: configs/inverter.yaml passes that when it gets no model.
    if not config.get(CONF_MODEL):
        config[CONF_MODEL] = inverter_family(config).name
    return config


INVERTER_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(HoymilesDtuInverter),
            cv.Required(CONF_SERIAL): validate_serial,
            cv.Optional(CONF_MODEL): cv.string,  # only shown in the logs
        }
    ),
    _default_model,
)

BASE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_INVERTERS): cv.All(
            cv.ensure_list(INVERTER_SCHEMA), cv.Length(min=1)
        ),
        cv.Optional(CONF_POLL_WITHOUT_TIME, default=False): cv.boolean,
    }
).extend(cv.polling_component_schema("15s"))


def validate_inverter_radio(radio):
    """Reject inverters that need another radio than this hub's.

    HM and HERF inverters only answer on 2.4 GHz (nRF24) and HMS inverters only on
    sub-GHz (CMT2300A), so a hub can never poll an inverter that belongs to the other radio.
    """

    def validator(config):
        for index, inverter in enumerate(config[CONF_INVERTERS]):
            family = inverter_family(inverter)
            if family.radio != radio:
                raise cv.Invalid(
                    f"{family.name} inverters go under {RADIOS[family.radio]}",
                    path=[CONF_INVERTERS, index, CONF_SERIAL],
                )
        return config

    return validator


def final_validate_time_source(config):
    """Reject a hub that would wait forever for a clock nothing sets."""
    if not config[CONF_POLL_WITHOUT_TIME] and not fv.full_config.get().get(CONF_TIME):
        raise cv.Invalid(
            "inverters are only polled once the clock is set, and nothing sets it: "
            "add a `time:` platform (e.g. sntp or homeassistant), or set "
            f"{CONF_POLL_WITHOUT_TIME}: true to send them the uptime instead"
        )
    return config


async def register_hub(var, config):
    """Code shared by both radio hubs: registration, options and the inverter list."""
    await cg.register_component(var, config)
    cg.add(var.set_poll_without_time(config[CONF_POLL_WITHOUT_TIME]))
    for inverter_config in config[CONF_INVERTERS]:
        inverter = cg.new_Pvariable(inverter_config[CONF_ID])
        cg.add(inverter.set_serial(inverter_config[CONF_SERIAL]))
        layout = inverter_family(inverter_config).layout
        cg.add(inverter.set_model(inverter_config[CONF_MODEL], layout))
        cg.add(var.add_inverter(inverter))


RADIO_SET_POWER_LIMIT_ACTION_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.use_id(HoymilesDtuBase),
        cv.Optional(CONF_PERCENT, default=100): cv.templatable(
            cv.int_range(min=0, max=100)
        ),
        cv.Optional(CONF_PERSISTENT, default=True): cv.templatable(cv.boolean),
    }
)


# Only forwards its values to the hub, which queues the command for the radio's state
# machine, so it needs no C++ action class.
automation.register_apply_action(
    "hoymiles_dtu_base.radio_set_power_limit",
    RADIO_SET_POWER_LIMIT_ACTION_SCHEMA,
    automation.ApplyCall(
        "radio_set_power_limit({}, {})",
        ((CONF_PERCENT, cg.uint16), (CONF_PERSISTENT, cg.bool_)),
    ),
)
