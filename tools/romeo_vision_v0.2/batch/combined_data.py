"""All floor batches in one structure for the combined report, the charts and the films: load() -> dict(B1, B2, B3, legs, turns).
Every batch is evaluated in a process of its own (the batch is chosen by an environment variable) and cached in build/va2/combined.pkl."""
import os
import pickle
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent)]
WORK = {1: ROOT / "build" / "va", 3: ROOT / "build" / "va3", 2: ROOT / "build" / "va2"}          # in the order of recording
OUT = {1: ROOT / "delivery" / "floor_2026-12-26", 2: ROOT / "delivery" / "floor_2026-12-26_evening", 3: ROOT / "delivery" / "floor_2026-12-26_between"}


def evaluate(batch):
    import contextlib
    import io
    import oled_table
    import results_floor as F
    import wheels_floor as W
    B = F.build(WORK[batch])
    with contextlib.redirect_stdout(io.StringIO()):
        rows = oled_table.main(WORK[batch], OUT[batch])
    legs = [dict(batch=batch, **x) for r in B["runs"].values() if r["kind"] not in ("turn135",) for x in W.legs(r, B["roll"])]
    return dict(B=B, turns=[dict(batch=batch, **q) for q in rows if q["SRC_action"] != "F"], legs=legs)


def load(fresh=False):
    cache = WORK[2] / "combined.pkl"
    if fresh or not cache.exists():
        p = [subprocess.Popen([sys.executable, __file__, str(b)], env={**os.environ, "FLOOR_BATCH": str(b)}, stdout=subprocess.PIPE) for b in WORK]
        d = [pickle.loads(q.communicate()[0]) for q in p]
        out = dict(**{f"B{b}": q["B"] for b, q in zip(WORK, d)}, legs=[x for q in d for x in q["legs"]], turns=[x for q in d for x in q["turns"]])
        first = {}
        for t in out["turns"]:                                  # first turn of a run: stopping time T is still the preset 140 ms
            t["first_turn"] = first.setdefault(t["run"], t["step"]) == t["step"]
        pickle.dump(out, open(cache, "wb"))
    return pickle.load(open(cache, "rb"))


if __name__ == "__main__":
    pickle.dump(evaluate(int(sys.argv[1])), sys.stdout.buffer)
