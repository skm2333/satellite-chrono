"""Regenerate the stage-4 data, regression checks and offline replay."""

from concurrent.futures import ProcessPoolExecutor
from capture_motion import OUT, TRIALS, STEPS, FINE, compute, save
from capture_verify import verify
from capture_publish import publish


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    tasks = [
        (tr, h)
        for h in reversed(STEPS)
        for tr in TRIALS
        if h == FINE or tr.key in ("center", "short", "slow_side")
    ]
    with ProcessPoolExecutor(max_workers=4) as pool:
        result = list(pool.map(compute, tasks))
    save("metrics.csv", [x[0] for x in result])
    save("events.csv", [e for x in result for e in x[1]])
    if not verify():
        raise SystemExit("Capture checks failed")
    publish()


if __name__ == "__main__":
    main()
