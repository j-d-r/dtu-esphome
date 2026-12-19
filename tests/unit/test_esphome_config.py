from pathlib import Path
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
