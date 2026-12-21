from pathlib import Path
import sys

import pytest

pytest.importorskip("esphome")
sys.path.insert(0, str(Path(__file__).parents[2] / "components"))
from hoymiles_dtu_base import parse_serial  # noqa: E402


def test_parse_serial():
    # Hexadecimal, like Ahoy: read as decimal, the serial would give the wrong nRF address
    # (01 0D 08 F1 CD). The address itself is checked in tests/native/test_protocol.cpp.
    assert parse_serial("116182806989") == 0x116182806989
    assert parse_serial("114A12345678") == 0x114A12345678
    assert parse_serial(" 114a12345678 ") == 0x114A12345678
    for bad in (116182806989, "11618280698", "1161828069890", "11618280698G"):
        with pytest.raises(ValueError):
            parse_serial(bad)
