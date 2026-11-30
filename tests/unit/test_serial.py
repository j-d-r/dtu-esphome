import sys
from pathlib import Path

import pytest

pytest.importorskip("esphome")
sys.path.insert(0, str(Path(__file__).parents[2] / "components"))
from hoymiles_dtu_base import parse_serial  # noqa: E402


def test_inverter_config_serial_is_hex():
    # The inverter `serial:` config (validate_serial in __init__.py) interprets the
    # printed digits as hexadecimal, exactly like Ahoy. Guard against a regression
    # back to decimal, which would transmit to the wrong nRF address (01 0D 08 F1 CD).
    # The serial -> radio address mapping is checked in tests/native/test_protocol.cpp.
    assert parse_serial("116182806989") == 0x116182806989


def test_parse_serial_rejects_bad_input():
    assert parse_serial("114A12345678") == 0x114A12345678
    assert parse_serial(" 114a12345678 ") == 0x114A12345678
    for bad in (116182806989, "11618280698", "1161828069890", "11618280698G"):
        with pytest.raises(ValueError):
            parse_serial(bad)
