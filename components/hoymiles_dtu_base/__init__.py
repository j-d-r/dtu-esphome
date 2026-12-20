import logging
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

_LOGGER = logging.getLogger(__name__)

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

# Radios, with the hub component and display name of each.
NRF24 = "nrf24"
CMT = "cmt2300a"
RADIOS = {
    NRF24: ("hoymiles_dtu_rf24", "nRF24"),
    CMT: ("hoymiles_dtu_cmt", "CMT2300A"),
}
# The radio hub components whose `inverters:` lists define the inverters.
HUB_DOMAINS = tuple(domain for domain, _ in RADIOS.values())


class Family(NamedTuple):
    """A hardware family: every model in it shares one record layout."""

    radio: str  # NRF24 or CMT
    channels: int  # DC inputs
    layout: MockObj  # HmModelLayout in protocol.cpp, with the same number of inputs
    prefixes: tuple[str, ...]  # serial prefixes, as printed (first 4 hex digits)


# Serial prefixes from OpenDTU (isValidSerial of each model class) and Ahoy (hmSystem.h).
HM_1CH = Family(NRF24, 1, hoymiles_dtu_ns.HM_1CH_LAYOUT, ("1022", "1121", "1122"))
HM_2CH = Family(NRF24, 2, hoymiles_dtu_ns.HM_2CH_LAYOUT, ("1042", "1141", "1142"))
HM_4CH = Family(NRF24, 4, hoymiles_dtu_ns.HM_4CH_LAYOUT, ("1062", "1161", "1162"))
HERF_1CH = Family(NRF24, 1, hoymiles_dtu_ns.HERF_1CH_LAYOUT, ("2841",))
HERF_2CH = Family(NRF24, 2, hoymiles_dtu_ns.HMS_2CH_LAYOUT, ("2821",))
HERF_4CH = Family(NRF24, 4, hoymiles_dtu_ns.HM_4CH_LAYOUT, ("2801",))
HMS_1CH = Family(CMT, 1, hoymiles_dtu_ns.HM_1CH_LAYOUT, ("1124",))
HMS_1CH_V2 = Family(CMT, 1, hoymiles_dtu_ns.HMS_1CH_V2_LAYOUT, ("1125", "1400"))
HMS_2CH = Family(
    CMT, 2, hoymiles_dtu_ns.HMS_2CH_LAYOUT, ("1143", "1144", "1146", "114A", "1410")
)
HMS_4CH = Family(
    CMT, 4, hoymiles_dtu_ns.HMS_4CH_LAYOUT, ("1164", "1166", "1420", "1421")
)


# Every supported model: YAML name -> family.
MODELS = {
    "hm_300": HM_1CH,
    "hm_350": HM_1CH,
    "hm_400": HM_1CH,
    "hm_600": HM_2CH,
    "hm_700": HM_2CH,
    "hm_800": HM_2CH,
    "hm_1000": HM_4CH,
    "hm_1200": HM_4CH,
    "hm_1500": HM_4CH,
    "herf_300": HERF_1CH,
    "herf_600": HERF_2CH,
    "herf_800": HERF_2CH,
    "herf_1600": HERF_4CH,
    "herf_1800": HERF_4CH,
    "hms_300": HMS_1CH,
    "hms_350": HMS_1CH,
    "hms_400": HMS_1CH,
    "hms_450": HMS_1CH,
    "hms_500": HMS_1CH,
    "hms_450_v2": HMS_1CH_V2,
    "hms_500_v2": HMS_1CH_V2,
    "hms_600": HMS_2CH,
    "hms_700": HMS_2CH,
    "hms_800": HMS_2CH,
    "hms_900": HMS_2CH,
    "hms_1000": HMS_2CH,
    "hms_1600": HMS_4CH,
    "hms_1800": HMS_4CH,
    "hms_2000": HMS_4CH,
}


def model_name(model):
    """Name as printed on the inverter: hms_450_v2 -> HMS-450 v2."""
    return model.upper().replace("_V2", " v2").replace("_", "-")


def find_inverter_model(full_config, inverter_id):
    """Model key (e.g. "hms_1000") of the inverter with this id, or None."""
    for domain in HUB_DOMAINS:
        hub = full_config.get(domain)
        if hub is None:
            continue
        for inverter in hub.get(CONF_INVERTERS, []):
            if inverter[CONF_ID].id == inverter_id.id:
                return inverter[CONF_MODEL]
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
        return parse_serial(value)
    except ValueError as err:
        raise cv.Invalid(str(err)) from err


def _validate_inverter(config):
    # The serial's first four printed digits identify the hardware family, which in
    # turn fixes the record layout: pairing the wrong model with a serial decodes to
    # plausible-looking nonsense rather than failing. Only warn, though - the prefix
    # lists are what OpenDTU and Ahoy know about, and Hoymiles keeps adding
    # hardware revisions.
    prefixes = MODELS[config[CONF_MODEL]].prefixes
    prefix = f"{config[CONF_SERIAL] >> 32:04X}"
    if prefix not in prefixes:
        expected = " or ".join(prefixes)
        _LOGGER.warning(
            "hoymiles_dtu_base: inverter serial %012X starts with %s, but model %s "
            "is normally sold with serial prefix %s. Double-check the label - a "
            "mismatched model decodes the telemetry with the wrong field offsets.",
            config[CONF_SERIAL],
            prefix,
            config[CONF_MODEL],
            expected,
        )
    return config


INVERTER_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(HoymilesDtuInverter),
            cv.Required(CONF_SERIAL): validate_serial,
            cv.Required(CONF_MODEL): cv.one_of(*MODELS, lower=True),
        }
    ),
    _validate_inverter,
)

BASE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_INVERTERS): cv.All(
            cv.ensure_list(INVERTER_SCHEMA), cv.Length(min=1)
        ),
        cv.Optional(CONF_POLL_WITHOUT_TIME, default=False): cv.boolean,
    }
).extend(cv.polling_component_schema("15s"))


def validate_inverter_models(radio):
    """Reject inverter models that need another radio than this hub's.

    HM and HERF inverters only answer on 2.4 GHz (nRF24) and HMS inverters only on
    sub-GHz (CMT2300A), so a hub can never poll a model that belongs to the other radio.
    """

    def validator(config):
        for index, inverter in enumerate(config[CONF_INVERTERS]):
            model = inverter[CONF_MODEL]
            needed = MODELS[model].radio
            if needed != radio:
                component, name = RADIOS[needed]
                raise cv.Invalid(
                    f"{model} needs the {name} radio: configure it under {component}",
                    path=[CONF_INVERTERS, index, CONF_MODEL],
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
        model = inverter_config[CONF_MODEL]
        cg.add(inverter.set_model(model_name(model), MODELS[model].layout))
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
