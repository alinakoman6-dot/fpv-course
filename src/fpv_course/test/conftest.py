import os
import sys

import pytest

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PACKAGE_ROOT not in sys.path:
    sys.path.insert(0, PACKAGE_ROOT)

CONFIG_DIR = os.path.join(PACKAGE_ROOT, "config")
WORLD_SDF = os.path.join(PACKAGE_ROOT, "worlds", "fpv_arena.sdf")


@pytest.fixture
def config_path():
    return os.path.join(CONFIG_DIR, "variant9.yaml")


@pytest.fixture
def scenario_dir():
    return os.path.join(CONFIG_DIR, "scenarios")


@pytest.fixture
def world_sdf():
    return WORLD_SDF
