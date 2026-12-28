"""Counts the headline numbers again from the raw trials, without the code of run.py.

It decides "in the bin" itself from the block's last position.
"""

import json
import sys
from collections import Counter

rows = [json.loads(x) for x in open(sys.argv[1] if len(sys.argv) > 1 else "results/trials.jsonl")]
plans = {}
for mode in ("none", "recovery"):
    mine = [r for r in rows if r["mode"] == mode]
    count = Counter()
    for r in mine:
        x, y, z = r["block_at_end"]
        inside = 0.25 < x < 0.45 and 0.32 < y < 0.52 and z < 0.05
        count["trials"] += 1
        count["in the bin"] += inside
        count["disagrees with run.py"] += inside != r["in_bin"]
        count["moved without a heartbeat"] += r["moved_without_heartbeat"] > 0
        count["claimed, but empty"] += r["says"] == "placed" and not inside
        count["fault that ends, in the bin"] += inside and r["kind"] != "none" and not r["lasting"]
        count["fault that ends"] += r["kind"] != "none" and not r["lasting"]
        count["lasting fault, stopped"] += r["lasting"] and r["says"] == "stopped"
        count["lasting fault"] += r["lasting"]
        count["fault never happened"] += not r["fault_happened"]
    plans[mode] = [(r["trial"], r["kind"], r.get("step"), r.get("after"), r.get("seconds"), r["block"]) for r in mine]
    print(mode, dict(count))
    usual = sorted(r["took"] for r in mine if r["kind"] == "none")
    lost = sorted(r["recovery_seconds"] for r in mine if r["recoveries"] and r["in_bin"])
    print("  took without a fault:", usual[0], "to", usual[-1], "s; recoveries that ended in the bin:", len(lost),
          "; seconds lost:", lost)
print("same faults in both modes:", plans["none"] == plans["recovery"])
