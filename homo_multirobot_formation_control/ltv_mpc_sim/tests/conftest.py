import sys
from pathlib import Path

import pytest


PACKAGE_PARENT = Path(__file__).resolve().parents[2]
if str(PACKAGE_PARENT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_PARENT))


@pytest.fixture
def default_config_path() -> Path:
    return Path(__file__).resolve().parents[1] / "config" / "default.yaml"
