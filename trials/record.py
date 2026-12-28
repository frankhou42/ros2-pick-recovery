"""Records the bags for the replay tests: one short run for each kind of fault."""

import argparse
import shutil
import signal
import subprocess
import time
from pathlib import Path

from cell import Cell

PLANS = {
    "no-fault": {"kind": "none"},
    "sensor": {"kind": "sensor", "step": "approach", "after": 0.3, "seconds": 3},
    "heartbeat": {"kind": "heartbeat", "step": "carry", "after": 0.3, "seconds": 3},
}


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, default=Path("bags"))
    p.add_argument("--can", default="vcan0")
    a = p.parse_args()
    with Cell(True, a.can) as cell:
        for name, plan in PLANS.items():
            shutil.rmtree(a.out / name, ignore_errors=True)
            a.out.mkdir(parents=True, exist_ok=True)
            bag = subprocess.Popen(["ros2", "bag", "record", "--use-sim-time", "-s", "mcap", "-o",
                                    str(a.out / name), "--topics", "/can/frames", "/block/sensed",
                                    "/fault", "/task/step", "/cup/holding"])  # fmt: skip
            time.sleep(3)
            r = cell.trial({"block": [0.45, -0.2], "lasting": False, **plan})
            bag.send_signal(signal.SIGINT)
            bag.wait(20)
            assert r["in_bin"] and r["fault_happened"], r
            # A slow computer can delay a heartbeat by itself. Such a run is no use as a fixture.
            assert r["recoveries"] == (plan["kind"] != "none"), r
            print(name, r["took"], "s")


if __name__ == "__main__":
    main()
