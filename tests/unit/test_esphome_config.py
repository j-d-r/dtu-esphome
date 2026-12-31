from pathlib import Path
import re
import subprocess

import pytest

REPO = Path(__file__).parents[2]
CONFIG_DIR = REPO / "tests" / "components" / "hoymiles_dtu"

CONFIGS = sorted(path.name for path in CONFIG_DIR.glob("test.*.yaml"))


@pytest.mark.parametrize("config_name", CONFIGS)
def test_config_validates(config_name, esphome):
    config = CONFIG_DIR / config_name
    result = subprocess.run(
        [esphome, "config", str(config)],
        cwd=REPO,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert result.returncode == 0, result.stdout


def test_extra_informations_are_optional(esphome):
    """The fixture has an inverter without extra_informations, one with true and one with false."""
    result = subprocess.run(
        [esphome, "config", str(CONFIG_DIR / "test.packages.yaml")],
        cwd=REPO,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    for name in ("Last Alarm", "Hardware Model", "Firmware Version"):
        assert f"name: HM1200 {name}" in result.stdout
        assert f"name: HM400 {name}" not in result.stdout
        assert f"name: HMS800 {name}" not in result.stdout


def test_package_power_limit_control(esphome):
    """None by default, one in percent with power_limit_control, in watts with power_limit_in_watt."""
    result = subprocess.run(
        [esphome, "config", str(CONFIG_DIR / "test.packages.yaml")],
        cwd=REPO,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    numbers = re.search(r"^number:\n((?:[ -].*\n)+)", result.stdout, re.MULTILINE)
    assert numbers is not None, result.stdout
    assert re.findall(r"power_limit: *\n +name: (.+)", numbers[1]) == [
        "HM1200 Power Limit",
        "HMS800 Power Limit",
    ]
    assert re.findall(r"power_limit_in_watt: (\w+)", numbers[1]) == ["true", "false"]
    assert re.findall(r"rated_power: (\d+)", numbers[1]) == ["1200", "0"]
    assert re.findall(r"unit_of_measurement: (\S+)", numbers[1]) == ["W", "'%'"]


def test_package_irradiation(esphome):
    """panel_power is for every input, panel_power_<n> for one, and 0 or nothing for none."""
    result = subprocess.run(
        [esphome, "config", str(CONFIG_DIR / "test.packages.yaml")],
        cwd=REPO,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    found = re.findall(
        r"name: (\w+ CH\d) Irradiation\n\s+panel_power: (\d+)", result.stdout
    )
    assert sorted(found) == [
        ("HM1200 CH1", "440"),
        ("HM1200 CH2", "400"),
        ("HM1200 CH4", "440"),
        ("HMS800 CH2", "415"),
    ]
