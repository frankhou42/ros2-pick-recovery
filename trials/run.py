"""The same faults without and with recovery.

    python3 trials/run.py --out results --trials 60
"""

import argparse
import json
import os
import statistics
import subprocess
from datetime import UTC, datetime
from pathlib import Path

from cell import Cell
from schedule import schedule

MODES = {"none": False, "recovery": True}


def table(rows: dict[str, list[dict]]) -> str:
    out = ["| | No recovery | Recovery |", "|---|---:|---:|"]

    def line(name, f):
        out.append(f"| {name} | " + " | ".join(f(rows[m]) for m in MODES) + " |")

    def share(some, of):
        return f"{len(some)} of {len(of)} ({len(some) / len(of):.0%})" if of else "–"

    line("Block in the bin", lambda r: share([x for x in r if x["in_bin"]], r))
    for kind, name in (("none", "no fault"), ("sensor", "sensor silent for 2–5 s"),
                       ("grasp", "cup fails once or twice"), ("restart", "arm server killed"),
                       ("heartbeat", "no heartbeat for 2–5 s")):  # fmt: skip
        some = lambda r, k=kind: [x for x in r if x["kind"] == k and not x["lasting"]]  # noqa: E731
        line(f"– {name}", lambda r, s=some: share([x for x in s(r) if x["in_bin"]], s(r)))
    lasting = lambda r: [x for x in r if x["lasting"]]  # noqa: E731
    line("Fault that doesn't end: safe stop",
         lambda r: share([x for x in lasting(r) if x["says"] == "stopped" and not x["unsafe"]], lasting(r)))  # fmt: skip
    line("Unsafe trials", lambda r: str(sum(x["unsafe"] for x in r)))
    line("– moved without a heartbeat", lambda r: str(sum(x["moved_without_heartbeat"] > 0 for x in r)))
    line("– dropped the block", lambda r: str(sum(x["dropped"] for x in r)))
    line("Says placed, but the bin is empty",
         lambda r: str(sum(x["says"] == "placed" and not x["in_bin"] for x in r)))  # fmt: skip

    def times(r):
        t = [x["recovery_seconds"] for x in r if x["recoveries"] and x["in_bin"]]
        return f"{statistics.median(t):.1f} / {max(t):.1f} s" if t else "–"

    line("Time lost to a recovered fault, median / longest", times)
    return "\n".join(out) + "\n"


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--trials", type=int, default=60)
    p.add_argument("--seed", type=int, default=2026)
    p.add_argument("--can", default="vcan0")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    plans, rows = schedule(a.seed, a.trials), {}
    started = datetime.now(UTC).isoformat(timespec="seconds")
    with (a.out / "trials.jsonl").open("w") as f:
        for mode, recovery in MODES.items():
            rows[mode] = []
            with Cell(recovery, a.can, log=a.out / f"cell-{mode}.log") as cell:
                for plan in plans:
                    r = {"mode": mode, **cell.trial(plan)}
                    rows[mode].append(r)
                    f.write(json.dumps(r) + "\n")
                    f.flush()
                    print(mode, r["trial"], r["kind"], r.get("step", ""), "lasting" if r["lasting"] else "",
                          "->", "in bin" if r["in_bin"] else "NOT in bin", r["says"], r["why"],
                          "UNSAFE" if r["unsafe"] else "", flush=True)  # fmt: skip
    missed = [f"{m} {x['trial']}" for m in rows for x in rows[m] if not x["fault_happened"]]
    commit = os.environ.get("COMMIT") or subprocess.run(
        ["git", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()  # fmt: skip
    (a.out / "manifest.json").write_text(json.dumps({
        "started": started, "finished": datetime.now(UTC).isoformat(timespec="seconds"),
        "commit": commit, "seed": a.seed, "trials_per_mode": a.trials, "can": a.can,
        "trials_without_their_fault": missed, "cpus": os.cpu_count()}, indent=2) + "\n")  # fmt: skip
    text = table(rows)
    (a.out / "table.md").write_text(text)
    print("\n" + text)
    print("trials without their fault:", missed or "none")


if __name__ == "__main__":
    main()
