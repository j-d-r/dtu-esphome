import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).parents[2]
CONFIG_DIR = REPO / "tests" / "components" / "hoymiles_dtu"

CONFIGS = [
    "test.esp32-arduino.yaml",
    "test.hm-readonly.yaml",
    "test.multi-model.yaml",
    "test.hms-cmt.yaml",
    "test.hms-cmt-software.yaml",
    "test.hms-cmt-shared-spi.yaml",
    "test.dual-radio.yaml",
    "test.rp2350-rf24.yaml",
    "test.rp2350-cmt.yaml",
    "test.esp8266-rf24.yaml",
    "test.esp8266-cmt.yaml",
]


@pytest.mark.parametrize("config_name", CONFIGS)
def test_config_validates(config_name):
    esphome = shutil.which("esphome")
    if esphome is None:
        pytest.skip("esphome executable not found")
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
