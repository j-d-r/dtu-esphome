from pathlib import Path
import sys

import pytest

pytest.importorskip("esphome")
sys.path.insert(0, str(Path(__file__).parents[2] / "components"))
from esphome.const import CONF_ID, CONF_MODEL  # noqa: E402
from hoymiles_dtu_base import (  # noqa: E402
    CONF_SERIAL,
    FAMILY_BY_PREFIX,
    INVERTER_SCHEMA,
    inverter_family,
)

RF24 = "hoymiles_dtu_rf24"
CMT = "hoymiles_dtu_cmt"

# Serial prefix -> name, hub and layout, per OpenDTU (the HM_*, HMS_* and HERF_* classes) and Ahoy.
EXPECTED = {
    "1022 1121 1122": ("HM 300/350/400", RF24, "HM_1CH_LAYOUT"),
    "1042 1141 1142": ("HM 600/700/800", RF24, "HM_2CH_LAYOUT"),
    "1062 1161 1162": ("HM 1000/1200/1500", RF24, "HM_4CH_LAYOUT"),
    "2841": ("HERF 300", RF24, "HERF_1CH_LAYOUT"),
    "2821": ("HERF 600/800", RF24, "HERF_2CH_LAYOUT"),
    "2801": ("HERF 1600/1800", RF24, "HERF_4CH_LAYOUT"),
    "1124": ("HMS 300/350/400/450/500", CMT, "HMS_1CH_LAYOUT"),
    "1125 1400": ("HMS 450/500 v2", CMT, "HMS_V2_1CH_LAYOUT"),
    "1143 1144 1146 114a 1410": ("HMS 600/700/800/900/1000", CMT, "HMS_2CH_LAYOUT"),
    "1164 1166 1420 1421": ("HMS 1600/1800/2000", CMT, "HMS_4CH_LAYOUT"),
}


def validate(**config):
    return INVERTER_SCHEMA({CONF_ID: "inv", **config})


@pytest.mark.parametrize(
    "prefix,expected",
    [(prefix, value) for key, value in EXPECTED.items() for prefix in key.split()],
)
def test_serial_selects_the_family(prefix, expected):
    """A wrong layout decodes to plausible nonsense, so nothing else would notice."""
    inverter = validate(**{CONF_SERIAL: prefix + "00000001"})
    family = inverter_family(inverter)
    layout = str(family.layout).rpartition("::")[2]
    assert (inverter[CONF_MODEL], family.hub, layout) == expected


def test_no_other_prefix_is_accepted():
    assert {p.lower() for p in FAMILY_BY_PREFIX} == set(" ".join(EXPECTED).split())


@pytest.mark.parametrize(
    "model,shown", [("My roof", "My roof"), ("", "HM 1000/1200/1500")]
)
def test_model_is_a_free_name(model, shown):
    inverter = validate(**{CONF_SERIAL: "116100000001", CONF_MODEL: model})
    assert inverter[CONF_MODEL] == shown
