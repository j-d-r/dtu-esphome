"""Tools the tests run. A missing one skips the test locally but fails it in CI."""

import os
import shutil

import pytest


def _find_tool(*names: str) -> str:
    for name in names:
        path = shutil.which(name)
        if path is not None:
            return path
    message = f"{names[0]} not found"
    if os.environ.get("CI"):
        pytest.fail(message)
    pytest.skip(message)


@pytest.fixture(scope="session")
def compiler() -> str:
    return _find_tool("c++", "g++", "clang++")


@pytest.fixture(scope="session")
def esphome() -> str:
    return _find_tool("esphome")
