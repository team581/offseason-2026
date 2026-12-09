#!/usr/bin/env python3
"""Compare Trailblazer 3 autos between a baseline revision and the working tree.

Runs every auto on both alliances and every robot in the VS Code preview worker, with and
without a fixed set of disturbances, and reports the metrics in
openspec/changes/per-module-constraints/measurements.md. Exits 1 when any metric is worse than
the baseline by more than its tolerance.
"""

import argparse
import io
import json
import math
import os
import re
import shutil
import subprocess
import tarfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKER = "com.team581.trailblazer3.preview.WarmPreviewWorker"
ROBOTS = ["581", "9991", "9981"]
ALLIANCES = ["Blue", "Red"]
CACHE = "trailblazer-comparisons-v2"

# Metric: (label, worse when, tolerance). "higher" means a larger value is worse.
METRICS = {
    "driveSeconds": ("Drive time (s)", "higher", 0.02),
    "peakSpeed": ("Peak speed (m/s)", None, 0),
    "maxCrossTrackMeters": ("Cross-track (m)", "higher", 0.005),
    "minClearanceMeters": ("Clearance (m)", "lower", 0.005),
    "headingOvershootDeg": ("Heading overshoot (deg)", "higher", 0.5),
    "headingToleranceMisses": ("Tolerance misses", "higher", 0),
    "errorCount": ("Errors", "higher", 0),
    "plannedClips": ("Planned clips", "higher", 0),
    "moduleAuditFailures": ("Audit failures", "higher", 0),
}
# Disturbed runs are judged on recovery only.
DISTURBED_METRICS = [
    "driveSeconds",
    "maxCrossTrackMeters",
    "minClearanceMeters",
    "headingToleranceMisses",
]
DISTURBANCES = [
    "push-along",
    "push-across",
    "push-back-keepout",
    "spin",
    "vision-position-jump",
    "vision-heading-jump",
]


def run(args, cwd=ROOT, **kwargs):
    return subprocess.run(args, cwd=cwd, check=True, **kwargs)


def build(root):
    run(
        [
            str(root / "gradlew"),
            ":comp-bot:writePreviewClasspathManifest",
            "--console=plain",
            "-q",
        ],
        cwd=root,
    )
    return json.loads(
        (root / ".gradle/trailblazer-preview/classpath.manifest").read_text()
    )


def checkout(ref):
    revision = run(
        ["git", "rev-parse", "--verify", f"{ref}^{{commit}}"],
        capture_output=True,
        text=True,
    ).stdout.strip()
    path = ROOT / ".gradle/trailblazer-compare" / revision
    if not path.exists():
        path.mkdir(parents=True)
        try:
            archive = run(["git", "archive", revision], capture_output=True).stdout
            with tarfile.open(fileobj=io.BytesIO(archive)) as files:
                files.extractall(path, filter="data")
        except BaseException:
            shutil.rmtree(path)
            raise
    return revision, path


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def heading_overshoot(result):
    """Worst angle, in degrees, past a segment's final heading after first reaching it."""
    by_segment = {}
    for sample in result["trajectory"]:
        by_segment.setdefault(sample["segmentId"], []).append(sample)
    targets = {}
    for waypoint in result["waypoints"]:
        if waypoint.get("targetHeadingRadians") is not None:
            targets[waypoint["segmentId"]] = waypoint["targetHeadingRadians"]
    worst = 0.0
    for segment, samples in by_segment.items():
        if segment not in targets or not samples:
            continue
        headings = [samples[0]["headingRadians"]]
        for sample in samples[1:]:
            headings.append(
                headings[-1] + wrap(sample["headingRadians"] - headings[-1])
            )
        # The heading the segment settled on, unwrapped, so half turns have a direction.
        target = headings[-1]
        turn = target - headings[0]
        if abs(turn) < math.radians(1):
            continue
        direction = math.copysign(1.0, turn)
        reached = False
        for heading in headings:
            past = direction * (heading - target)
            reached = reached or past >= 0
            if reached:
                worst = max(worst, math.degrees(past))
    return worst


def metrics(result):
    trajectory = result["trajectory"]
    driving = [s for s in trajectory if s["status"] != "IDLE"]
    counts = {}
    for s in driving:
        if s["limitingFactor"] not in ("NONE",):
            counts[s["limitingFactor"]] = counts.get(s["limitingFactor"], 0) + 1
    total = sum(counts.values())
    errors = sorted(
        {d["code"] for d in result["diagnostics"] if d["severity"] == "ERROR"}
    )
    return {
        "driveSeconds": round(result["totalDurationSeconds"], 3),
        "peakSpeed": round(
            max((s["achievedSpeedMetersPerSec"] for s in trajectory), default=0), 6
        ),
        "maxCrossTrackMeters": round(result["maxCrossTrackErrorMeters"], 6),
        "minClearanceMeters": round(result["minClearanceMeters"], 6),
        "headingOvershootDeg": round(heading_overshoot(result), 2),
        "headingToleranceMisses": sum(
            1 for a in result["headingArrivals"] if not a["withinTolerance"]
        ),
        "errors": errors,
        "errorCount": len(errors),
        "warnings": sorted(
            {d["code"] for d in result["diagnostics"] if d["severity"] == "WARNING"}
        ),
        "moduleAuditFailures": result.get("moduleAuditFailures", 0),
        # Absent before schema version 2, when obstacles were avoided instead of reported.
        "plannedClips": sum(
            1 for c in result.get("clips", []) if c["kind"] == "PLANNED"
        ),
        "limiterShare": {
            k: round(v / total, 3) for k, v in sorted(counts.items()) if total
        },
    }


def disturbance_events(name, reference):
    """A fixed disturbance, placed from the undisturbed baseline run of the same auto."""
    trajectory = [s for s in reference["trajectory"] if s["status"] == "RUNNING"]
    if not trajectory:
        return []
    # Mid-drive: the first moving sample after 40% of the first segment's driving time.
    first = [s for s in trajectory if s["segmentId"] == trajectory[0]["segmentId"]]
    at = first[0]["timestampSeconds"] + 0.4 * (
        first[-1]["timestampSeconds"] - first[0]["timestampSeconds"]
    )
    sample = min(first, key=lambda s: abs(s["timestampSeconds"] - at))
    if name == "push-back-keepout":
        moving = [s for s in trajectory if s["achievedSpeedMetersPerSec"] > 0.5]
        if moving:
            sample = min(moving, key=lambda s: s["clearanceMeters"])
    speed = math.hypot(sample["vxMetersPerSec"], sample["vyMetersPerSec"])
    ux, uy = (
        (sample["vxMetersPerSec"] / speed, sample["vyMetersPerSec"] / speed)
        if speed > 1e-3
        else (1.0, 0.0)
    )
    t = round(sample["timestampSeconds"], 3)
    base = {
        "id": name,
        "enabled": True,
        "frame": "FIELD",
        "timestampSeconds": t,
        "durationSeconds": 0.2,
        "dxMeters": 0.0,
        "dyMeters": 0.0,
        "dThetaDegrees": 0.0,
        "dvxMetersPerSec": 0.0,
        "dvyMetersPerSec": 0.0,
        "dOmegaDegreesPerSec": 0.0,
        "triggerRelatch": False,
    }
    if name == "push-along":
        return [
            dict(
                base,
                kind="PUSH",
                dxMeters=0.2 * ux,
                dyMeters=0.2 * uy,
                dvxMetersPerSec=0.8 * ux,
                dvyMetersPerSec=0.8 * uy,
            )
        ]
    if name == "push-across":
        return [
            dict(
                base,
                kind="PUSH",
                dxMeters=-0.15 * uy,
                dyMeters=0.15 * ux,
                dvxMetersPerSec=-0.8 * uy,
                dvyMetersPerSec=0.8 * ux,
            )
        ]
    if name == "push-back-keepout":
        return [
            dict(
                base,
                kind="PUSH",
                dxMeters=-0.3 * ux,
                dyMeters=-0.3 * uy,
                dvxMetersPerSec=-1.0 * ux,
                dvyMetersPerSec=-1.0 * uy,
            )
        ]
    if name == "spin":
        return [dict(base, kind="PUSH", dThetaDegrees=20.0, dOmegaDegreesPerSec=180.0)]
    if name == "vision-position-jump":
        return [
            dict(
                base,
                kind="VISION_JUMP",
                durationSeconds=0.0,
                dxMeters=-0.15 * uy,
                dyMeters=0.15 * ux,
            )
        ]
    if name == "vision-heading-jump":
        return [dict(base, kind="VISION_JUMP", durationSeconds=0.0, dThetaDegrees=10.0)]
    raise ValueError(name)


class Worker:
    def __init__(self, root, manifest):
        java_home = os.environ.get("JAVA_HOME")
        java = str(Path(java_home) / "bin/java") if java_home else shutil.which("java")
        wpilib_java = Path.home() / "wpilib/2026/jdk/bin/java"
        if not java_home and wpilib_java.exists():
            java = str(wpilib_java)
        if java is None:
            raise RuntimeError("Java not found; set JAVA_HOME or install WPILib")
        native = manifest["jniLibraryPath"]
        env = dict(
            os.environ,
            LD_LIBRARY_PATH=native,
            DYLD_LIBRARY_PATH=native,
            DYLD_FALLBACK_LIBRARY_PATH=native,
        )
        self.log_path = root / ".gradle/trailblazer-preview/compare-worker.log"
        self.log = self.log_path.open("w")
        self.process = subprocess.Popen(
            [
                java,
                f"-Djava.library.path={native}",
                "-cp",
                os.pathsep.join(manifest["classpathEntries"]),
                WORKER,
                "--stdio",
                "--workspace",
                str(root),
            ],
            cwd=root,
            env=env,
            text=True,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self.log,
        )
        assert self.process.stdin is not None
        assert self.process.stdout is not None
        self.stdin = self.process.stdin
        self.stdout = self.process.stdout
        ready = self.receive()
        if ready.get("type") != "ready":
            raise RuntimeError(ready)

    def receive(self):
        while True:
            line = self.stdout.readline()
            if not line:
                raise RuntimeError(f"Preview worker stopped; see {self.log_path}")
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                self.log.write(line)

    def preview(self, auto, alliance, robot, disturbances):
        request = {
            "id": "compare",
            "method": "preview",
            "params": {
                "autoClass": auto,
                "scope": "WHOLE_AUTO",
                "alliance": alliance,
                "robotConfigId": robot,
                "seed": 581,
                "disturbances": disturbances,
            },
        }
        self.stdin.write(json.dumps(request) + "\n")
        self.stdin.flush()
        response = self.receive()
        if not response.get("ok"):
            return None, response.get("errorMessage") or "preview failed"
        return response["result"], None

    def close(self):
        self.process.terminate()
        self.process.wait()
        self.log.close()


def run_cases(root, cases, references, raw_dir=None):
    """Runs (auto, alliance, robot, disturbance) cases; references hold undisturbed runs."""
    worker = Worker(root, build(root))
    rows = {}
    try:
        for auto, alliance, robot, disturbance in cases:
            key = (auto, alliance, robot, disturbance)
            events = []
            if disturbance != "none":
                reference = references.get((auto, alliance, robot))
                if reference is None:
                    continue
                events = disturbance_events(disturbance, reference)
            result, failure = worker.preview(auto, alliance, robot, events)
            if result is None:
                rows[key] = {
                    "failure": failure,
                    "errors": ["PREVIEW_FAILED"],
                    "errorCount": 1,
                }
                continue
            if disturbance == "none":
                references.setdefault((auto, alliance, robot), result)
            rows[key] = metrics(result)
            if raw_dir:
                name = "-".join(key) + ".json"
                (raw_dir / name).write_text(json.dumps(result))
    finally:
        worker.close()
    return rows


def regressions(before, after, names):
    found = []
    for name in names:
        _, worse, tolerance = METRICS[name]
        if worse is None or name not in before or name not in after:
            continue
        delta = after[name] - before[name]
        if (worse == "higher" and delta > tolerance + 1e-9) or (
            worse == "lower" and -delta > tolerance + 1e-9
        ):
            found.append((name, before[name], after[name]))
    return found


def fmt(value):
    if isinstance(value, float):
        return f"{value:.3f}"
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ref", default="HEAD", help="Baseline branch or commit")
    parser.add_argument(
        "--auto", action="append", help="Auto class; repeat for multiple autos"
    )
    parser.add_argument("--robot", action="append", choices=ROBOTS)
    parser.add_argument(
        "--no-disturbances", action="store_true", help="Skip the disturbance suite"
    )
    parser.add_argument(
        "--baseline-only",
        action="store_true",
        help="Only measure the baseline revision (reproduce measurements-before.json)",
    )
    parser.add_argument("--output", type=Path, help="Save every number as JSON")
    parser.add_argument("--raw-dir", type=Path, help="Save raw preview results here")
    args = parser.parse_args()

    autos = args.auto or sorted(
        p.stem
        for p in (ROOT / "comp-bot/src/main/java/frc/robot/autos").glob("*.java")
        if re.search(r"\bextends\s+TrailblazerAuto<", p.read_text())
    )
    robots = args.robot or ROBOTS
    disturbances = ["none"] + ([] if args.no_disturbances else DISTURBANCES)
    undisturbed = [
        (a, side, r, "none") for a in autos for side in ALLIANCES for r in robots
    ]
    disturbed = [
        (a, side, r, d)
        for a in autos
        for side in ALLIANCES
        for r in robots
        for d in disturbances
        if d != "none"
    ]
    started = time.monotonic()
    revision, base_root = checkout(args.ref)
    if args.raw_dir:
        (args.raw_dir / "before").mkdir(parents=True, exist_ok=True)
        (args.raw_dir / "after").mkdir(parents=True, exist_ok=True)

    cache_dir = base_root / ".gradle" / CACHE
    cache_dir.mkdir(parents=True, exist_ok=True)
    cache_file = cache_dir / "results.json"
    cached = json.loads(cache_file.read_text()) if cache_file.exists() else {}
    references = {}
    wanted = undisturbed + disturbed
    missing = [c for c in wanted if "|".join(c) not in cached]
    if missing:
        # Undisturbed runs must come first: they place the disturbances.
        need = sorted(set(missing) | set(undisturbed), key=lambda c: c[3] != "none")
        rows = run_cases(
            base_root,
            need,
            references,
            args.raw_dir / "before" if args.raw_dir else None,
        )
        for key, row in rows.items():
            cached["|".join(key)] = row
        refs_file = cache_dir / "references.json"
        refs_file.write_text(
            json.dumps({"|".join(k): v for k, v in references.items()})
        )
        cache_file.write_text(json.dumps(cached))
    else:
        references = {
            tuple(k.split("|")): v
            for k, v in json.loads((cache_dir / "references.json").read_text()).items()
        }
    before = {c: cached.get("|".join(c)) for c in wanted}

    if args.baseline_only:
        after = before
    else:
        after = run_cases(
            ROOT,
            undisturbed + disturbed,
            dict(references),
            args.raw_dir / "after" if args.raw_dir else None,
        )

    failed = []
    print(f"\nBaseline: {revision[:12]} ({args.ref})\n")
    print(
        "| Auto | Alliance | Robot | Disturbance | Metric | Before | After | Change |"
    )
    print("|---|---|---|---|---|---:|---:|---:|")
    report = []
    for case in wanted:
        old, new = before.get(case), after.get(case)
        if old is None or new is None:
            continue
        names = list(METRICS) if case[3] == "none" else DISTURBED_METRICS
        for name in names:
            if name not in old or name not in new:
                continue
            delta = new[name] - old[name]
            print(
                f"| {case[0]} | {case[1]} | {case[2]} | {case[3]} | {METRICS[name][0]} | "
                f"{fmt(old[name])} | {fmt(new[name])} | {delta:+.3f} |"
            )
        bad = regressions(old, new, names)
        for name, b, a in bad:
            failed.append((*case, name, b, a))
        report.append(
            {
                "auto": case[0],
                "alliance": case[1],
                "robot": case[2],
                "disturbance": case[3],
                "before": old,
                "after": new,
                "regressions": [n for n, _, _ in bad],
            }
        )
    if failed:
        print("\nRegressions:")
        for auto, alliance, robot, disturbance, name, b, a in failed:
            print(
                f"- {auto} {alliance} {robot} {disturbance}: {METRICS[name][0]} "
                f"{fmt(b)} -> {fmt(a)} ({a - b:+.3f})"
            )
    print(
        f"\nElapsed: {time.monotonic() - started:.1f}s. "
        "Drive time covers driving segments, not shooting waits."
    )
    if args.output:
        args.output.write_text(
            json.dumps({"revision": revision, "rows": report}, indent=2) + "\n"
        )
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
