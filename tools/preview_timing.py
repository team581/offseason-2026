#!/usr/bin/env python3
"""Time the Trailblazer 3 preview worker on a baseline revision and the working tree.

For each tree it starts the warm worker, then times the first preview of each auto and the median
of repeated warm previews of the same request, with the size of the result. The worker is the one
the VS Code preview runs, so these are the worker's share of a first preview and a warm refresh.
Run both trees on the same machine; the times are only comparable to each other.

    uv run tools/preview_timing.py --ref 9c2b3627
"""

import argparse
import json
import statistics
import time

from compare_tb3 import ROOT, Worker, build, checkout

AUTOS = ["RightTrenchAuto", "LeftTrenchAuto", "TrailblazerTrenchRotationAuto"]


def time_tree(root, repeats):
    manifest = build(root)
    started = time.perf_counter()
    worker = Worker(root, manifest)
    ready_s = time.perf_counter() - started
    rows = {}
    try:
        for auto in AUTOS:
            times = []
            size = 0
            for _ in range(repeats + 1):
                t0 = time.perf_counter()
                result, failure = worker.preview(auto, "Blue", "581", [])
                times.append(time.perf_counter() - t0)
                if result is None:
                    raise RuntimeError(f"{auto}: {failure}")
                size = len(json.dumps(result))
            rows[auto] = {
                "firstSeconds": times[0],
                "warmMedianSeconds": statistics.median(times[1:]),
                "resultBytes": size,
            }
    finally:
        worker.close()
    return {"readySeconds": ready_s, "autos": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--ref", required=True, help="Baseline branch or commit")
    parser.add_argument("--repeats", type=int, default=5, help="Warm previews per auto")
    parser.add_argument("--output", help="Save the numbers as JSON")
    args = parser.parse_args()

    revision, baseline_root = checkout(args.ref)
    before = time_tree(baseline_root, args.repeats)
    after = time_tree(ROOT, args.repeats)

    print(
        f"Worker ready: {before['readySeconds']:.2f} s -> {after['readySeconds']:.2f} s"
    )
    print()
    print("| Auto | First (s) | Warm median (s) | Result (KB) |")
    print("|---|---|---|---|")
    for auto in AUTOS:
        b = before["autos"][auto]
        a = after["autos"][auto]
        print(
            f"| {auto} | {b['firstSeconds']:.3f} -> {a['firstSeconds']:.3f} "
            f"| {b['warmMedianSeconds']:.3f} -> {a['warmMedianSeconds']:.3f} "
            f"| {b['resultBytes'] / 1024:.0f} -> {a['resultBytes'] / 1024:.0f} |"
        )
    if args.output:
        with open(args.output, "w") as f:
            json.dump(
                {"baseline": revision, "before": before, "after": after}, f, indent=2
            )


if __name__ == "__main__":
    main()
