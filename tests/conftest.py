import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "trials"))
CAN = os.environ.get("CAN", "vcan0")


@pytest.fixture(scope="session")
def cell():
    from cell import Cell

    with Cell(recovery=True, can=CAN, log="/tmp/cell-tests.log") as c:
        yield c
