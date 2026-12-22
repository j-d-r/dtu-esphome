# Development

Run all commands from the repository root.

The Python tooling is managed with [uv](https://docs.astral.sh/uv/). Install
the pinned versions (`uv.lock`) of esphome, pytest, pre-commit, clang-format
and clang-tidy into `.venv` with:

```sh
uv sync
```

Every command below goes through `uv run`, which uses that environment. To
change a version, edit `[dependency-groups]` in `pyproject.toml` and run
`uv lock`. Intel macOS is not supported: esphome's own pins conflict there.

Run local checks with:

```sh
uv run pre-commit run --all-files
```

Run the unit tests (native C++ decoder and hub tests, and config validation)
with:

```sh
uv run pytest tests/unit
```

Tests that need `esphome` or a C++ compiler are skipped when it is missing, but
fail when the `CI` environment variable is set.

`tests/native/test_hub.cpp` runs the real hub code (scheduling, retries, record
handling) against simulated inverters and a simulated clock. ESPHome's classes
are replaced by the stand-ins in `tests/native/stubs/`, and the radio drivers
by fakes. Of the drivers, only the CMT2300A frequency table is tested
(`tests/native/test_cmt.cpp`).

Compile the basic ESP32 fixture (nRF24/HM) and the HMS one (CMT2300A, no `spi:`
bus) with:

```sh
uv run esphome compile tests/components/hoymiles_dtu/test.esp32-arduino.yaml
uv run esphome compile tests/components/hoymiles_dtu/test.hms-cmt.yaml
```

Format the C++ sources, and lint them with clang-tidy using ESPHome's
`.clang-tidy`:

```sh
uv run clang-format -i components/*/*.{h,cpp}
uv run scripts/clang-tidy.py   # add --fix to apply fix-its, --no-compile to reuse builds
```

`scripts/clang-tidy.py` compiles the ESP-IDF fixtures (`test.esp32-idf.yaml`
and `test.hms-cmt-idf.yaml`) to get real compiler flags, then runs clang-tidy
on the repo sources. It needs `esphome` and clang-tidy 23 (the version ESPHome
pins) on the `PATH`, which `uv run` provides. It uses `clang-tidy-23` if
present, otherwise `clang-tidy` with a warning when that is another version.
`--clang-tidy PATH` overrides it.

Hardware-in-the-loop checklists live in `tests/manual/`:
[`hm_readonly/`](../tests/manual/hm_readonly/README.md) for HM telemetry and
[`hms_cmt/`](../tests/manual/hms_cmt/README.md) for HMS,
of which only telemetry was seen working on hardware.
