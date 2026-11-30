import importlib.util
from pathlib import Path

import pytest


def load_protocol_module():
    component = Path(__file__).parents[2] / "components" / "hoymiles_dtu_base"
    path = component / "protocol.py"
    spec = importlib.util.spec_from_file_location("hoymiles_protocol", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_inverter_config_serial_is_hex():
    # The inverter `serial:` config (validate_serial in __init__.py) interprets the
    # printed digits as hexadecimal, exactly like Ahoy. Guard against a regression
    # back to decimal, which would transmit to the wrong nRF address (01 0D 08 F1 CD).
    # The serial -> radio address mapping is checked in tests/native/test_protocol.cpp.
    protocol = load_protocol_module()
    packed = protocol.parse_serial("116182806989")
    assert packed == 0x116182806989


def test_parse_serial_rejects_bad_input():
    protocol = load_protocol_module()
    assert protocol.parse_serial("114A12345678") == 0x114A12345678
    assert protocol.parse_serial(" 114a12345678 ") == 0x114A12345678
    for bad in (116182806989, "11618280698", "1161828069890", "11618280698G"):
        with pytest.raises(ValueError):
            protocol.parse_serial(bad)

