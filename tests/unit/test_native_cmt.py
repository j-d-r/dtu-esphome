"""Compile and run the native test of the CMT2300A frequency table (tests/native/test_cmt.cpp)."""

from pathlib import Path
import subprocess

REPO = Path(__file__).parents[2]
COMPONENTS = REPO / "components"
NATIVE = REPO / "tests" / "native"


def test_native_cmt(tmp_path, compiler):
    # The sources include each other as "esphome/components/<name>/...".
    include = tmp_path / "include" / "esphome" / "components"
    include.mkdir(parents=True)
    for component in COMPONENTS.iterdir():
        (include / component.name).symlink_to(component)

    binary = tmp_path / "test_cmt"
    for command in (
        [
            compiler,
            "-std=c++20",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{tmp_path / 'include'}",
            f"-I{NATIVE / 'stubs'}",
            str(NATIVE / "test_cmt.cpp"),
            str(COMPONENTS / "hoymiles_dtu_cmt" / "cmt2300a.cpp"),
            "-o",
            str(binary),
        ],
        [str(binary)],
    ):
        result = subprocess.run(
            command,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        assert result.returncode == 0, result.stdout
