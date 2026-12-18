"""Summarizes VisionReplayTest's results.json into the report's data files.

Usage: python3 summarize.py SCENARIOS_DIR OUT_DIR
"""

import json
import os
import statistics as st
import sys

SOURCES = {
    "limelight": "Real Limelight frames",
    "spot3": "Faux Spot, 3 cameras (300/s)",
    "spot6": "Faux Spot, 6 cameras (600/s)",
}
METHODS = {"today": "Today: every frame", "correction": "New: one per loop"}
CODE = open(os.path.abspath(__file__)).read()


def write(out_dir, name, rows, inputs):
    meta = [
        {"label": "summarize.py", "value": CODE, "type": "code", "lang": "python"},
        {"label": "Input", "value": inputs},
    ]
    with open(os.path.join(out_dir, name), "w") as f:
        json.dump({"rows": rows, "meta": meta}, f)


def main(scenarios, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    results = json.load(open(os.path.join(scenarios, "results.json")))

    summary = []
    for source, source_label in SOURCES.items():
        for method, method_label in METHODS.items():
            rs = [r for r in results if r["source"] == source and r["method"] == method]
            med = lambda k: st.median(r[k] for r in rs)
            hit = lambda o: st.mean(r["errorAfterHitM"][o] for r in rs) * 100
            summary.append(
                {
                    "key": f"{source}-{method}",
                    "source": source,
                    "sourceLabel": source_label,
                    "method": method,
                    "methodLabel": method_label,
                    "matches": len(rs),
                    "framesPerS": round(med("framesPerS"), 1),
                    "acceptedPct": round(
                        100
                        * sum(r["framesAccepted"] for r in rs)
                        / sum(r["framesPublished"] for r in rs),
                        1,
                    ),
                    "droppedPct": round(
                        100
                        * sum(r["framesDropped"] for r in rs)
                        / sum(r["framesAccepted"] for r in rs),
                        1,
                    ),
                    "estimatorCallsPerS": round(med("estimatorCallsPerS"), 1),
                    "errorMedianCm": round(med("errorMedianM") * 100, 2),
                    "errorP95Cm": round(med("errorP95M") * 100, 2),
                    "errorMaxCm": round(med("errorMaxM") * 100, 1),
                    "stillJitterMm": round(med("stillJitterMedianM") * 1000, 2),
                    "jitterP95Mm": round(med("jitterP95M") * 1000, 1),
                    "hit010Cm": round(hit("0.1"), 1),
                    "hit025Cm": round(hit("0.25"), 1),
                    "hit050Cm": round(hit("0.5"), 1),
                    "hit100Cm": round(hit("1.0"), 1),
                    "hit200Cm": round(hit("2.0"), 1),
                    "hits": sum(r["hits"] for r in rs),
                    "trustCoversPct": round(100 * med("trustCoversErrorShare"), 1),
                    "computeMeanUs": round(med("computeMeanMicros"), 1),
                    "estimatorMismatchMaxMm": round(
                        max(r["estimatorMismatchMaxM"] for r in rs) * 1000, 3
                    ),
                }
            )
    write(
        out_dir,
        "summary.json",
        summary,
        "results.json from VisionReplayTest: 7 comp matches with Limelight frames, "
        "8 with faux Spot frames, each replayed through both methods. "
        "Per-match values are combined by median across matches; drops are pooled.",
    )

    matches = []
    for r in sorted(results, key=lambda r: (r["source"], r["match"], r["method"])):
        matches.append(
            {
                "key": f"{r['match']}|{r['source']}|{r['method']}",
                "match": r["match"],
                "source": SOURCES[r["source"]],
                "method": METHODS[r["method"]],
                "distanceM": round(r["distanceM"]),
                "framesPerS": round(r["framesPerS"]),
                "droppedPct": round(
                    100 * r["framesDropped"] / max(1, r["framesAccepted"]), 1
                ),
                "errorMedianCm": round(r["errorMedianM"] * 100, 1),
                "errorP95Cm": round(r["errorP95M"] * 100, 1),
                "stillJitterMm": round(r["stillJitterMedianM"] * 1000, 1),
            }
        )
    write(out_dir, "matches.json", matches, "results.json from VisionReplayTest")

    trace_dir = os.path.join(scenarios, "MTTD-Q5_spot6")
    rows = {}
    for method in ("today", "correction"):
        lines = (
            open(os.path.join(trace_dir, f"loops_{method}.csv")).read().split("\n")[1:]
        )
        for line in lines:
            if not line:
                continue
            c = line.split(",")
            t = round(float(c[0]), 1)
            rows.setdefault(t, {"t": t})[f"{method}Cm"] = round(float(c[5]) * 100, 2)
    start = min(rows)
    trace = []
    for t in sorted(rows):
        row = rows[t]
        if "todayCm" in row and "correctionCm" in row and t - start >= 2:
            trace.append(
                {
                    "t": round(t - start, 1),
                    "todayCm": row["todayCm"],
                    "newCm": row["correctionCm"],
                }
            )
    hits = [
        round(float(l.split(",")[0]) - start, 2)
        for l in open(os.path.join(trace_dir, "hits.csv")).read().split("\n")
        if l
    ]
    write(
        out_dir,
        "trace.json",
        trace,
        "loops_today.csv and loops_correction.csv for MTTD Q5 with 6 faux Spot cameras, "
        f"sampled every 0.1 s. Simulated hits at {hits} s.",
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
