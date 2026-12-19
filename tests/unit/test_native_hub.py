"""Compile and run the native hub test against the real hub sources.

The scheduler, retries and record handling (dtu_base.cpp, dtu_cmt.cpp, dtu_rf24.cpp) run
against simulated inverters; see tests/native/test_hub.cpp. Skipped when no C++ compiler
exists.
"""

from pathlib import Path
import shutil
import subprocess

import pytest

REPO = Path(__file__).parents[2]
COMPONENTS = REPO / "components"
NATIVE = REPO / "tests" / "native"
SOURCES = (
    "hoymiles_dtu_base/protocol.cpp",
    "hoymiles_dtu_base/dtu_base.cpp",
    "hoymiles_dtu_cmt/dtu_cmt.cpp",
    "hoymiles_dtu_rf24/dtu_rf24.cpp",
)


def test_native_hub(tmp_path):
    compiler = next(filter(None, map(shutil.which, ("c++", "g++", "clang++"))), None)
    if compiler is None:
        pytest.skip("no C++ compiler available")

    # The sources include each other as "esphome/components/<name>/...".
    include = tmp_path / "include" / "esphome" / "components"
    include.mkdir(parents=True)
    for component in COMPONENTS.iterdir():
        (include / component.name).symlink_to(component)

    binary = tmp_path / "test_hub"
    result = subprocess.run(
        [
            compiler,
            "-std=c++20",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{tmp_path / 'include'}",
            f"-I{NATIVE / 'stubs'}",
            str(NATIVE / "test_hub.cpp"),
            *(str(COMPONENTS / source) for source in SOURCES),
            "-o",
            str(binary),
        ],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert result.returncode == 0, result.stdout

    result = subprocess.run(
        [str(binary)],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert result.returncode == 0, result.stdout
