"""Configurations that validate but must *warn*, checked through `esphome config`.

Sensor channels that do not match the inverter's DC inputs are reported as
warnings, and the config must still be accepted (the
telemetry is right either way): a channel the inverter does not have only ever reports NaN,
and a channel it has but the config omits is never published.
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
      name: warning-case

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
      inverters:
        - id: inv
          serial: "{serial}"
    """
)


def sensors(*entries):
    """A sensor: block with one hoymiles_dtu_base entry per tuple of channel numbers."""
    text = "sensor:\n"
    for numbers in entries:
        text += "  - platform: hoymiles_dtu_base\n    inverter_id: inv\n"
        text += f'    ac_power: {{name: "AC Power {len(text)}"}}\n'
        if numbers:
            text += "    channels:\n"
            for n in numbers:
                text += f"      - number: {n}\n"
                text += f'        dc_power: {{name: "CH{n} DC Power"}}\n'
    return text


EXTRA = "sensors will only ever report NaN"
MISSING = "but no sensors are declared for"

# (config, expected extra-channel text or None, expected missing-channel text or None)
CASES = [
    pytest.param(
        NRF24_HUB.format(serial="112100000000") + sensors((1, 2)),
        "(model HM 300/350/400) has 1 DC input, so its channel 2 sensors",
        None,
        id="hm-1-input-extra-channel-2",
    ),
    pytest.param(
        # The v2 record is shaped like a 2-channel one but has a single DC input.
        CMT_HUB.format(serial="112500000000") + sensors((1, 2)),
        "its channel 2 sensors",
        None,
        id="hms-v2-extra-channel-2",
    ),
    pytest.param(
        NRF24_HUB.format(serial="116100000000") + sensors((1, 2)),
        None,
        "declared for channels 3, 4",
        id="hm-4-inputs-missing-3-4",
    ),
    pytest.param(
        CMT_HUB.format(serial="114400000000") + sensors((1, 3, 4)),
        "its channels 3, 4 sensors",
        "declared for channel 2",
        id="hms-2-inputs-extra-and-missing",
    ),
    pytest.param(
        NRF24_HUB.format(serial="116100000000") + sensors((1, 2, 3, 4)),
        None,
        None,
        id="hm-4-inputs-all-channels",
    ),
    pytest.param(
        # Channels spread over several entries, like the configs/ packages do.
        NRF24_HUB.format(serial="116100000000") + sensors((), (1, 2), (3, 4)),
        None,
        None,
        id="hm-4-inputs-split-entries",
    ),
    pytest.param(
        # No channels at all reads as deliberate (AC values only).
        CMT_HUB.format(serial="114400000000") + sensors(()),
        None,
        None,
        id="hms-no-channels",
    ),
    pytest.param(
        # Two entries, still one warning.
        CMT_HUB.format(serial="112500000000") + sensors((1,), (2,)),
        "its channel 2 sensors",
        None,
        id="hms-v2-extra-channel-split-entries",
    ),
    pytest.param(
        # Each inverter is only checked against its own channels.
        NRF24_HUB.format(serial="116100000000")
        + '    - id: inv2\n      serial: "112100000000"\n'
        + sensors((1, 2, 3, 4))
        + "  - platform: hoymiles_dtu_base\n    inverter_id: inv2\n"
        + '    channels:\n      - number: 1\n        dc_power: {name: "Other"}\n',
        None,
        None,
        id="two-inverters-all-channels",
    ),
]


@pytest.mark.parametrize("config_text,extra,missing", CASES)
def test_channel_warnings(tmp_path, esphome, config_text, extra, missing):
    config = tmp_path / "case.yaml"
    config.write_text(HEADER + "\n" + config_text)
    result = subprocess.run(
        [esphome, "config", str(config)],
        cwd=REPO,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert result.returncode == 0, result.stdout
    for marker, expected in ((EXTRA, extra), (MISSING, missing)):
        if expected is None:
            assert marker not in result.stdout, result.stdout
        else:
            # Reported once per inverter, however many sensor entries it has.
            assert result.stdout.count(marker) == 1, result.stdout
            assert expected in result.stdout, result.stdout
