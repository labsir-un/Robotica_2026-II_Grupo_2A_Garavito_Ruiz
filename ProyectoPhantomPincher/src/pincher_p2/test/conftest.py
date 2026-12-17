import sys
from pathlib import Path

import pytest
import yaml

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ))


@pytest.fixture
def cfg():
    return yaml.safe_load((RAIZ / "config" / "estacion2.yaml").read_text(encoding="utf-8"))
