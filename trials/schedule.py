"""Which fault happens when. The same seed gives both modes the same faults."""

import random

MOVES = ["approach", "descend", "lift", "carry", "place"]


def schedule(seed: int, trials: int) -> list[dict]:
    rng = random.Random(seed)
    out = []
    for i in range(trials):
        kind = ["none", "sensor", "grasp", "restart", "heartbeat"][i % 5]
        round_ = i // 5
        lasting = round_ % 4 == 3 and kind in ("sensor", "grasp", "heartbeat")
        t = {"trial": i, "kind": kind, "lasting": lasting,
             "block": [round(rng.uniform(0.38, 0.52), 3), round(rng.uniform(-0.3, -0.1), 3)]}  # fmt: skip
        after, seconds = round(rng.uniform(0.05, 0.5), 2), round(rng.uniform(2, 5), 1)
        if kind == "sensor":
            t |= {"step": ["sense", "approach"][round_ % 2], "after": after,
                  "seconds": 60 if lasting else seconds}  # fmt: skip
            if rng.random() < 0.5:  # somebody moves the block while nothing sees it
                x, y = t["block"]
                t["move"] = [round(x + rng.choice([-0.07, 0.07]), 3), round(y + 0.06, 3)]
        if kind == "grasp":
            t |= {"step": "approach", "after": 0, "count": 99 if lasting else rng.choice([1, 2])}
        if kind == "restart":
            t |= {"step": MOVES[round_ % 5], "after": after}
        if kind == "heartbeat":
            t |= {"step": MOVES[round_ % 5], "after": after, "seconds": 60 if lasting else seconds}
        out.append(t)
    return out
