"""Compile and run the native C++ protocol test against the real component sources.

This keeps the on-device decoder (components/hoymiles_dtu_base/protocol.cpp) under test
without a parallel Python re-implementation. Skipped when no C++ compiler exists.
"""

import ast
import contextlib
from pathlib import Path
import shutil
import subprocess

import pytest

REPO = Path(__file__).parents[2]
COMPONENT = REPO / "components" / "hoymiles_dtu_base"
NATIVE = REPO / "tests" / "native"


def _find_compiler() -> str | None:
    for candidate in ("c++", "g++", "clang++"):
        path = shutil.which(candidate)
        if path is not None:
            return path
    return None


def test_native_protocol(tmp_path):
    compiler = _find_compiler()
    if compiler is None:
        pytest.skip("no C++ compiler available")

    binary = tmp_path / "test_protocol"
    compile_cmd = [
        compiler,
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{COMPONENT}",
        f"-I{NATIVE / 'stubs'}",
        str(NATIVE / "test_protocol.cpp"),
        str(COMPONENT / "protocol.cpp"),
        "-o",
        str(binary),
    ]
    compile_result = subprocess.run(
        compile_cmd,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert compile_result.returncode == 0, compile_result.stdout

    run_result = subprocess.run(
        [str(binary)],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert run_result.returncode == 0, run_result.stdout


def _models() -> dict[str, tuple[str, int]]:
    """Enum name and DC inputs per model from the component's MODELS table, read without esphome.

    Module-level literal assignments (radio names) are evaluated as is; HmModel.X,
    Family(...) and ModelInfo(...) are replaced by stand-ins.
    """

    class _Enum:
        def __getattr__(self, name):
            return name

    def family(radio, channels, prefixes):
        return channels

    def model_info(model, channels):
        return model, channels

    namespace = {"HmModel": _Enum(), "Family": family, "ModelInfo": model_info}
    tree = ast.parse((COMPONENT / "__init__.py").read_text())
    for node in tree.body:
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target = node.targets[0]
        if not isinstance(target, ast.Name):
            continue
        if target.id == "MODELS":
            expression = ast.Expression(node.value)
            return eval(compile(expression, "MODELS", "eval"), namespace)
        value = node.value
        if (
            isinstance(value, ast.Call)
            and isinstance(value.func, ast.Name)
            and value.func.id == "Family"
        ):
            code = compile(ast.Expression(value), target.id, "eval")
            namespace[target.id] = eval(code, namespace)
            continue
        with contextlib.suppress(ValueError):
            namespace[target.id] = ast.literal_eval(value)
    raise AssertionError("MODELS not found")


def test_model_keys_match_enum():
    """Each YAML model name must select the C++ model of the same name."""
    for key, (enum_name, _) in _models().items():
        assert enum_name == key.upper()


def test_channel_counts_match_cpp(tmp_path):
    """MODELS channel counts (config warnings) must agree with protocol.cpp."""
    compiler = _find_compiler()
    if compiler is None:
        pytest.skip("no C++ compiler available")

    counts = {model: channels for model, (_, channels) in _models().items()}
    lines = "\n".join(
        f'  std::printf("{model} %u\\n", hm_model_channel_count({model.upper()}));'
        for model in counts
    )
    program = tmp_path / "channel_counts.cpp"
    program.write_text(
        '#include "protocol.h"\n#include <cstdio>\n#include <cstring>\n'
        # protocol.cpp needs this ESPHome function; stubbed like in test_protocol.cpp.
        "namespace esphome {\n"
        "void get_mac_address_raw(uint8_t *mac) { memset(mac, 0, 6); }\n"
        "}  // namespace esphome\n"
        "using namespace esphome::hoymiles_dtu;\n"
        f"int main() {{\n{lines}\n  return 0;\n}}\n"
    )
    binary = tmp_path / "channel_counts"
    compile_result = subprocess.run(
        [
            compiler,
            "-std=c++17",
            f"-I{COMPONENT}",
            f"-I{NATIVE / 'stubs'}",
            str(program),
            str(COMPONENT / "protocol.cpp"),
            "-o",
            str(binary),
        ],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert compile_result.returncode == 0, compile_result.stdout

    output = subprocess.run(
        [str(binary)], text=True, stdout=subprocess.PIPE, check=True
    ).stdout
    pairs = (line.split() for line in output.splitlines())
    cpp_counts = {model: int(count) for model, count in pairs}
    assert cpp_counts == counts


def test_rp2_dtu_serial(tmp_path):
    """An RP2 without a MAC must derive its serial from the board's unique ID."""
    compiler = _find_compiler()
    if compiler is None:
        pytest.skip("no C++ compiler available")

    program = tmp_path / "rp2_serial.cpp"
    program.write_text(
        """\
#include "protocol.h"
#include <cstdio>
#include <cstring>
#include <pico/unique_id.h>

static uint8_t mac_[6];
static uint8_t id_[8];
namespace esphome {
void get_mac_address_raw(uint8_t *mac) { memcpy(mac, mac_, 6); }
}  // namespace esphome
void pico_get_unique_board_id(pico_unique_board_id_t *out) { memcpy(out->id, id_, 8); }

static void print_serial() {
  std::printf("%08X\\n", (unsigned) esphome::hoymiles_dtu::hm_generate_dtu_serial());
}

int main() {
  const uint8_t board[8] = {0, 0, 0, 0x10, 0x01, 0x23, 0x45, 0x67};
  memcpy(id_, board, 8);
  print_serial();  // no MAC
  id_[3] = 0x20;
  print_serial();  // another board: only the first half differs
  id_[7] = 0x68;
  print_serial();  // another board: only the second half differs
  const uint8_t mac[6] = {0x28, 0xCD, 0xC1, 0x01, 0x02, 0x03};
  memcpy(mac_, mac, 6);
  print_serial();  // a MAC wins over the board ID
  return 0;
}
"""
    )
    binary = tmp_path / "rp2_serial"
    compile_result = subprocess.run(
        [
            compiler,
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-DUSE_RP2",
            f"-I{COMPONENT}",
            f"-I{NATIVE / 'stubs'}",
            str(program),
            str(COMPONENT / "protocol.cpp"),
            "-o",
            str(binary),
        ],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    assert compile_result.returncode == 0, compile_result.stdout

    output = subprocess.run(
        [str(binary)], text=True, stdout=subprocess.PIPE, check=True
    ).stdout
    assert output.split() == ["81234577", "81234547", "81234548", "81010203"]
