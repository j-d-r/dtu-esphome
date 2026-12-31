"""Configurations that must be *rejected*, checked through `esphome config`.

The valid-config fixtures live in tests/components/hoymiles_dtu/ and are covered by
test_esphome_config.py. These are the guards that stop a config which would compile
and flash happily but never talk to the inverter: an inverter under the hub of a
radio it cannot use, a CMT2300A frequency the chip cannot tune to, or a CMT2300A
SPI host that a `spi:` bus already owns, or no source for the time the polls need.
"""

from pathlib import Path
import subprocess
import textwrap

import pytest

REPO = Path(__file__).parents[2]
COMPONENTS = REPO / "components"

HEADER = textwrap.dedent(
    f"""\
    esphome:
      name: invalid-case

    esp32:
      board: esp32dev
      framework:
        type: arduino

    external_components:
      - source:
          type: local
          path: {COMPONENTS}
        components: [hoymiles_dtu_base, hoymiles_dtu_rf24, hoymiles_dtu_cmt]
    """
)

NRF24_HUB = textwrap.dedent(
    """\
    spi:
      id: dtu_spi
      clk_pin: GPIO18
      mosi_pin: GPIO23
      miso_pin: GPIO19

    hoymiles_dtu_rf24:
      id: dtu
      poll_without_time: true
      spi_id: dtu_spi
      cs_pin: GPIO5
      ce_pin: GPIO4
      inverters:
        - id: inv
          serial: "{serial}"
        """
)

CMT_HUB = textwrap.dedent(
    """\
    hoymiles_dtu_cmt:
      id: dtu
      poll_without_time: true
      sclk_pin: GPIO12
      sdio_pin: GPIO14
      csb_pin: GPIO27
      fcsb_pin: GPIO26
    {extra}
      inverters:
        - id: inv
          serial: "{serial}"
        """
)


def spi_buses(*interfaces):
    """`spi:` buses claiming hardware hosts, one per `interface:` value given."""
    buses = "".join(
        f"  - id: other_spi_{index}\n"
        f"    clk_pin: GPIO{18 + index * 3}\n"
        f"    mosi_pin: GPIO{19 + index * 3}\n"
        f"    interface: {interface}\n"
        for index, interface in enumerate(interfaces)
    )
    return "spi:\n" + buses + "\n"


VALID_HUB = NRF24_HUB.format(serial="116182806989")

CASES = [
    pytest.param(
        # Unquoted, YAML reads an all-digit serial as a decimal number.
        NRF24_HUB.format(serial="116182806989").replace(
            '"116182806989"', "116182806989"
        ),
        "serial must be a quoted string",
        id="serial-not-quoted",
    ),
    pytest.param(
        NRF24_HUB.format(serial="1161828069890"),
        "12 hexadecimal digits",
        id="serial-too-long",
    ),
    pytest.param(
        CMT_HUB.format(serial="114512345678", extra=""),
        "no supported inverter has a serial starting with 1145",
        id="serial-unknown-prefix",
    ),
    pytest.param(
        NRF24_HUB.format(serial="114400000000"),
        "HMS 600/700/800/900/1000 inverters go under hoymiles_dtu_cmt",
        id="hms-serial-on-nrf24",
    ),
    pytest.param(
        CMT_HUB.format(serial="116182806989", extra=""),
        "inverters go under hoymiles_dtu_rf24",
        id="hm-serial-on-cmt2300a",
    ),
    pytest.param(
        CMT_HUB.format(serial="284100000000", extra=""),
        "inverters go under hoymiles_dtu_rf24",
        id="herf-serial-on-cmt2300a",
    ),
    pytest.param(
        CMT_HUB.format(serial="114400000000", extra="  frequency: 865.1MHz"),
        "multiple of 250 kHz",
        id="frequency-off-grid",
    ),
    pytest.param(
        CMT_HUB.format(serial="114400000000", extra="  frequency: 900MHz"),
        "eu band",
        id="frequency-outside-region-band",
    ),
    pytest.param(
        spi_buses("any")
        + CMT_HUB.format(serial="114400000000", extra="  interface: spi2"),
        "already used by a `spi:` bus",
        id="cmt-host-taken-by-spi-bus",
    ),
    pytest.param(
        spi_buses("hardware", "hardware")
        + CMT_HUB.format(serial="114400000000", extra="  interface: hardware"),
        "no hardware SPI host left",
        id="cmt-no-hardware-host-left",
    ),
    pytest.param(
        NRF24_HUB.format(serial="116182806989").replace(
            "  poll_without_time: true\n", ""
        ),
        "nothing sets it: add a `time:` platform",
        id="hm-no-time-source",
    ),
    pytest.param(
        CMT_HUB.format(serial="114400000000", extra="").replace(
            "  poll_without_time: true\n", ""
        ),
        "nothing sets it: add a `time:` platform",
        id="hms-no-time-source",
    ),
    pytest.param(
        CMT_HUB.format(
            serial="114400000000",
            extra="  region: us\n  frequency: 904MHz",
        ),
        "us band (905-925 MHz)",
        id="frequency-outside-us-band",
    ),
    pytest.param(
        CMT_HUB.format(
            serial="114400000000",
            extra="  region: brazil\n  frequency: 914MHz",
        ),
        "brazil band (915-928 MHz)",
        id="frequency-outside-brazil-band",
    ),
    pytest.param(
        CMT_HUB.format(serial="114400000000", extra="  interface: hardware").replace(
            "sclk_pin: GPIO12", "sclk_pin: {number: GPIO12, inverted: true}"
        ),
        "hardware SPI cannot drive inverted",
        id="inverted-pin-on-hardware-spi",
    ),
    pytest.param(
        NRF24_HUB[: NRF24_HUB.index("  inverters:")] + "  inverters: []\n",
        "length of value must be at least 1",
        id="no-inverters",
    ),
    pytest.param(
        VALID_HUB + "text_sensor:\n  - platform: hoymiles_dtu_base\n    dtu_id: dtu\n"
        '    status: {name: "Status"}\n',
        "status requires inverter_id",
        id="status-without-inverter-id",
    ),
    pytest.param(
        VALID_HUB + "text_sensor:\n  - platform: hoymiles_dtu_base\n    dtu_id: dtu\n"
        '    firmware_version: {name: "Firmware"}\n',
        "firmware_version requires inverter_id",
        id="firmware-version-without-inverter-id",
    ),
    pytest.param(
        VALID_HUB + "text_sensor:\n  - platform: hoymiles_dtu_base\n"
        '    inverter_id: inv\n    last_radio_error: {name: "Error"}\n',
        "last_radio_error requires dtu_id",
        id="radio-error-without-dtu-id",
    ),
    pytest.param(
        VALID_HUB + "text_sensor:\n  - platform: hoymiles_dtu_base\n",
        "Must contain at least one of inverter_id, dtu_id",
        id="text-sensor-without-id",
    ),
    pytest.param(
        VALID_HUB + "interval:\n  - interval: 1h\n    then:\n"
        "      - hoymiles_dtu_base.set_power_limit:\n"
        "          id: dtu\n          percent: 101\n",
        "value must be at most 100",
        id="power-limit-above-100",
    ),
    pytest.param(
        VALID_HUB + "number:\n  - platform: hoymiles_dtu_base\n"
        '    power_limit: {name: "Limit"}\n',
        "'inverter_id' is a required option",
        id="number-without-inverter-id",
    ),
    pytest.param(
        VALID_HUB + "number:\n  - platform: hoymiles_dtu_base\n"
        '    inverter_id: inv\n    power_limit: {name: "Limit", power_limit_in_watt: true}\n',
        "'rated_power' is required with 'power_limit_in_watt'",
        id="power-limit-in-watt-without-rated-power",
    ),
    pytest.param(
        VALID_HUB + "output:\n  - platform: hoymiles_dtu_base\n    inverter_id: inv\n",
        "'power_limit' is a required option",
        id="output-without-power-limit",
    ),
]


def assert_rejected(tmp_path, esphome, text, expected_message):
    config = tmp_path / "invalid.yaml"
    config.write_text(text)
    result = subprocess.run(
        [esphome, "config", str(config)],
        cwd=REPO,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert result.returncode != 0, result.stdout
    assert expected_message in result.stdout, result.stdout


@pytest.mark.parametrize("hub,expected_message", CASES)
def test_config_is_rejected(tmp_path, esphome, hub, expected_message):
    assert_rejected(tmp_path, esphome, HEADER + "\n" + hub, expected_message)


def test_hardware_spi_is_rejected_off_esp32(tmp_path, esphome):
    esp32 = "esp32:\n  board: esp32dev\n  framework:\n    type: arduino\n"
    assert esp32 in HEADER
    header = HEADER.replace(esp32, "esp8266:\n  board: d1_mini\n")
    hub = CMT_HUB.format(serial="114400000000", extra="  interface: hardware")
    # GPIO26/27 do not exist on an ESP8266.
    hub = hub.replace("GPIO27", "GPIO5").replace("GPIO26", "GPIO4")
    assert_rejected(
        tmp_path,
        esphome,
        header + "\n" + hub,
        "hardware 3-wire SPI is only available on ESP32",
    )


def test_irradiation_needs_panel_power(tmp_path, esphome):
    config = tmp_path / "case.yaml"
    config.write_text(
        HEADER
        + "\n"
        + NRF24_HUB.format(serial="112100000000")
        + "\nsensor:\n  - platform: hoymiles_dtu_base\n    inverter_id: inv\n"
        + '    channels:\n      - number: 1\n        irradiation: {name: "Irradiation"}\n'
    )
    result = subprocess.run(
        [esphome, "config", str(config)],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert result.returncode != 0
    assert "'panel_power' is a required option" in result.stdout


def test_package_power_limit_in_watt_needs_rated_power(tmp_path, esphome):
    package = (
        "\npackages:\n  inverter: !include\n"
        f"    file: {REPO / 'configs' / 'inverter.yaml'}\n"
        "    vars: {type: rf24, dtu_id: dtu, id: inv2, name: HM400, channels: 1,\n"
        '      serial: "112100000001", power_limit_control: true, power_limit_in_watt: true}\n'
    )
    assert_rejected(
        tmp_path,
        esphome,
        HEADER + "\n" + VALID_HUB + package,
        "'rated_power' is required with 'power_limit_in_watt'",
    )
