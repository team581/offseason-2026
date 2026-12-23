#!/usr/bin/env python3
"""Run Trailblazer 3 autos in the preview on different simulated robots and flag regressions.

Every case is one auto, alliance, robot, drive profile, and disturbance, named
`<Auto>:<Alliance>:<Robot>:<Profile>:<Disturbance>`, ex. `RightTrenchAuto:Red:581:lag95-mismatch:none`.
Profiles come from tools/tb3_profiles.json: `default` is the robot's own TrailblazerConfig, `<name>`
is a variant that Trailblazer also expects, and `<name>-mismatch` moves like the variant while
Trailblazer keeps the robot's own profile.

The last part can also be a start: `wheels-sideways`, `wheels-tangent`, `wheels-x` and `wheels-mixed`
set where the wheels point first, and `start-turned` and `start-moving` set how an align is pressed.
Aligns are named `<Class>.<Sequence>`, ex. `HubFrontAlign.READY`.

Each case is compared with its baseline in tools/tb3_baselines.json. Exits 1 when a case regresses
or its preview fails.

    python3 tools/compare_tb3.py                      # every case, both alliances
    python3 tools/compare_tb3.py --case <ID>          # repeat one case
    python3 tools/compare_tb3.py --update-baseline    # accept the current numbers
"""

import argparse
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tarfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKER = "com.team581.trailblazer3.preview.WarmPreviewWorker"
# Sequences started from anywhere, like a teleop auto align press.
SEQUENCES = {
    "HubFrontAlign.READY": "frc.robot.auto_align.HubFrontAlign",
    "HubFrontAlign.NOT_READY": "frc.robot.auto_align.HubFrontAlign",
    "RightTrenchAlign.READY": "frc.robot.auto_align.RightTrenchAlign",
    "RightTrenchAlign.NOT_READY": "frc.robot.auto_align.RightTrenchAlign",
}
ROBOTS = ["581", "9991", "9981"]
ALLIANCES = ["Blue", "Red"]
PROFILES_FILE = ROOT / "tools/tb3_profiles.json"
BASELINE_FILE = ROOT / "tools/tb3_baselines.json"

# Metric: (label, worse when, tolerance). "higher" means a larger value is worse.
METRICS = {
    "driveSeconds": ("Drive time (s)", "higher", 0.02),
    "peakSpeed": ("Peak speed (m/s)", None, 0),
    "maxCrossTrackMeters": ("Peak path error (m)", "higher", 0.005),
    "minClearanceMeters": ("Clearance (m)", "lower", 0.005),
    "headingOvershootDeg": ("Heading overshoot (deg)", "higher", 0.5),
    "yawFinishLagSeconds": ("Turn finishes after drive (s)", "higher", 0.02),
    "headingToleranceMisses": ("Heading misses", "higher", 0),
    "errorCount": ("Errors", "higher", 0),
    "plannedClips": ("Planned clips", "higher", 0),
    "moduleAuditFailures": ("Audit failures", "higher", 0),
}
# Where the wheels point before the robot first moves (they point forward in every other case).
WHEEL_STARTS = ["wheels-sideways", "wheels-tangent", "wheels-x", "wheels-mixed"]
# How the robot is facing or moving when a sequence starts.
SEQUENCE_STARTS = {
    "start-turned": {"startHeadingDegrees": 170.0},
    "start-moving": {
        "startXMeters": -1.65,
        "startYMeters": -2.5,
        "speedMetersPerSec": 1.5,
        "speedAngleDegrees": -40.0,
        "hold": "COAST",
    },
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
# Columns in the printed report.
REPORT = [
    "driveSeconds",
    "yawFinishLagSeconds",
    "maxCrossTrackMeters",
    "headingToleranceMisses",
    "minClearanceMeters",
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


def settled_since(samples, inside):
    """Time the last unbroken run of samples passing ``inside`` began, or None."""
    since = None
    for sample in samples:
        if not inside(sample):
            since = None
        elif since is None:
            since = sample["timestampSeconds"]
    return since


def yaw_finish_lag(result):
    """Worst time a stop's turn settles after its translation does, in seconds.

    Only stops whose last leg turns over 20 degrees count. Negative means the turn finished first.
    """
    stops = {}
    heading = None
    for waypoint in result["waypoints"]:
        target = waypoint.get("targetHeadingRadians")
        if target is None:
            continue
        if waypoint["passType"] == "STOP" and waypoint["anchorOffsetMeters"] == 0:
            stops[waypoint["segmentId"]] = (waypoint, heading)
        heading = target
    worst = None
    for segment, (stop, before) in stops.items():
        samples = [s for s in result["trajectory"] if s["segmentId"] == segment]
        if len(samples) < 2:
            continue
        only_point = sum(w["segmentId"] == segment for w in result["waypoints"]) == 1
        if before is None or only_point:
            before = samples[0]["headingRadians"]
        target = stop["targetHeadingRadians"]
        if abs(wrap(target - before)) < math.radians(20):
            continue
        moved = settled_since(
            samples,
            lambda s, stop=stop: (
                math.hypot(s["x"] - stop["x"], s["y"] - stop["y"])
                <= stop["withinMeters"]
                and s["achievedSpeedMetersPerSec"] <= 0.10
            ),
        )
        turned = settled_since(
            samples,
            lambda s, target=target: (
                abs(wrap(s["headingRadians"] - target)) <= math.radians(2)
                and abs(s["omegaRadiansPerSec"]) <= 0.10
            ),
        )
        if moved is not None and turned is not None:
            lag = turned - moved
            worst = lag if worst is None else max(worst, lag)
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
    align = result.get("align")
    # An align press is timed until it is aligned; one that never aligns counts its whole run.
    seconds = result["totalDurationSeconds"]
    if align and align.get("alignedSeconds") is not None:
        seconds = align["alignedSeconds"]
    lag = yaw_finish_lag(result)
    row = {
        "driveSeconds": round(seconds, 3),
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
    if lag is not None:
        row["yawFinishLagSeconds"] = round(lag, 3)
    return row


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
    def __init__(self, root, manifest, number=0):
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
        self.log_path = (
            root / f".gradle/trailblazer-preview/compare-worker-{number}.log"
        )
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

    def preview(self, auto, alliance, robot, disturbances, profiles=None, start="none"):
        params = {
            "autoClass": SEQUENCES.get(auto, auto),
            "scope": "WHOLE_AUTO",
            "alliance": alliance,
            "robotConfigId": robot,
            "seed": 581,
            "disturbances": disturbances,
        }
        params.update(profiles or {})
        if auto in SEQUENCES:
            params["scope"] = "SEGMENT"
            params["segmentId"] = auto.split(".")[1]
            params["align"] = {
                "startXMeters": -1.8,
                "startYMeters": 0.7,
                "startHeadingDegrees": 0.0,
                "speedMetersPerSec": 0.0,
                "releaseMs": 1500.0,
                "hold": "ZERO",
                "loopMs": 20.0,
                "sweep": False,
                "others": False,
                **SEQUENCE_STARTS.get(start, {}),
            }
            # The hub is approached from the side that is clear, and so is the trench.
            if start == "start-moving" and auto.startswith("RightTrench"):
                for key in ("startYMeters", "speedAngleDegrees"):
                    params["align"][key] *= -1
        if start == "wheels-mixed":
            angles = [math.radians(a) for a in (20, 160, -70, 95)]
            params["startModules"] = {"preset": "CUSTOM", "angles": angles}
        elif start in WHEEL_STARTS:
            params["startModules"] = {"preset": start.removeprefix("wheels-")}
        request = {"id": "compare", "method": "preview", "params": params}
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


def load_profiles():
    """Profile name -> (preview request fields, robots it runs on, description)."""
    profiles = {"default": ({}, ROBOTS, "robot's own")}
    for variant in json.loads(PROFILES_FILE.read_text())["variants"]:
        name, overrides = variant["name"], variant["profile"]
        robots = variant.get("robots", ROBOTS)
        text = " ".join(f"{k}={v}" for k, v in overrides.items())
        profiles[name] = ({"expectedProfile": overrides}, robots, f"both {text}")
        profiles[f"{name}-mismatch"] = (
            {"simProfile": overrides},
            robots,
            f"sim {text}",
        )
    return profiles


def case_id(case):
    return ":".join(case)


def parse_case(text, profiles):
    parts = text.split(":")
    if len(parts) == 4:
        parts.append("none")
    if len(parts) != 5:
        raise SystemExit(
            f"Bad case {text!r}; use <Auto>:<Alliance>:<Robot>:<Profile>[:<Disturbance>]"
        )
    auto, alliance, robot, profile, disturbance = parts
    if alliance not in ALLIANCES or robot not in ROBOTS:
        raise SystemExit(f"Bad alliance or robot in {text!r}")
    if profile not in profiles:
        raise SystemExit(f"Unknown profile {profile!r}; see {PROFILES_FILE.name}")
    if disturbance not in ["none", *DISTURBANCES, *WHEEL_STARTS, *SEQUENCE_STARTS]:
        raise SystemExit(f"Unknown disturbance {disturbance!r}")
    return (auto, alliance, robot, profile, disturbance)


def run_cases(cases, profiles, raw_dir=None, jobs=1):
    """Runs cases in the working tree's preview, split over ``jobs`` preview workers."""
    manifest = build(ROOT)
    # Cases of one (auto, alliance, robot) stay together: they share an undisturbed run.
    groups = {}
    for case in cases:
        groups.setdefault(case[:3], []).append(case)
    shares = [[] for _ in range(max(1, min(jobs, len(groups))))]
    for group in sorted(groups.values(), key=len, reverse=True):
        min(shares, key=len).extend(group)
    with ThreadPoolExecutor(len(shares)) as pool:
        futures = [
            pool.submit(run_share, share, profiles, raw_dir, manifest, number)
            for number, share in enumerate(shares)
        ]
        rows = {}
        for future in futures:
            rows.update(future.result())
    return rows


def run_share(cases, profiles, raw_dir, manifest, number):
    """Runs cases one after another in one preview worker."""
    worker = Worker(ROOT, manifest, number)
    # Each (auto, alliance, robot)'s undisturbed default run, which places its disturbances.
    references = {}
    rows = {}
    # Undisturbed default runs first: they place the disturbances.
    ordered = sorted(cases, key=lambda c: (c[4] != "none", c[3] != "default"))
    needed = {
        (a, side, r, "default", "none")
        for a, side, r, _, d in cases
        if d in DISTURBANCES
    }
    ordered = sorted(needed - set(cases)) + ordered
    try:
        for case in ordered:
            auto, alliance, robot, profile, disturbance = case
            events = []
            if disturbance in DISTURBANCES:
                reference = references.get((auto, alliance, robot))
                if reference is None:
                    rows[case] = {"failure": "no undisturbed run to place it"}
                    continue
                events = disturbance_events(disturbance, reference)
            result, failure = worker.preview(
                auto, alliance, robot, events, profiles[profile][0], disturbance
            )
            if result is None:
                rows[case] = {
                    "failure": failure,
                    "errors": ["PREVIEW_FAILED"],
                    "errorCount": 1,
                }
                continue
            if disturbance == "none" and profile == "default":
                references.setdefault((auto, alliance, robot), result)
            row = metrics(result)
            row["disturbanceEvents"] = events
            rows[case] = row
            if raw_dir:
                (raw_dir / (case_id(case).replace(":", "-") + ".json")).write_text(
                    json.dumps(result)
                )
    finally:
        worker.close()
    return {c: rows[c] for c in cases if c in rows}


def regressions(before, after, names):
    found = []
    for name in names:
        _, worse, tolerance = METRICS[name]
        if worse is None or name not in before or name not in after:
            continue
        delta = after[name] - before[name]
        if name == "yawFinishLagSeconds":
            # Finishing the turn long before the drive is as far off as finishing it long after.
            delta = abs(after[name]) - abs(before[name])
        if (worse == "higher" and delta > tolerance + 1e-9) or (
            worse == "lower" and -delta > tolerance + 1e-9
        ):
            found.append((name, before[name], after[name]))
    return found


def fmt(value):
    if isinstance(value, float):
        return f"{value:.3f}"
    return str(value)


def baseline_row(row):
    """The numbers a baseline keeps for a case."""
    keep = {k: row[k] for k in METRICS if k in row}
    keep["errors"] = row.get("errors", [])
    return keep


def load_baseline(path):
    return json.loads(path.read_text())["cases"] if path.exists() else {}


def save_baseline(path, cases):
    """One case per line, sorted, so a diff shows which cases changed."""
    lines = [
        f"  {json.dumps(k)}: {json.dumps(v, sort_keys=True)}"
        for k, v in sorted(cases.items())
    ]
    path.write_text('{"cases": {\n' + ",\n".join(lines) + "\n}}\n")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--case",
        action="append",
        help="Run only this case, ex. RightTrenchAuto:Red:581:lag95-mismatch:none; repeatable",
    )
    parser.add_argument(
        "--auto", action="append", help="Auto class; repeat for multiple autos"
    )
    parser.add_argument("--robot", action="append", choices=ROBOTS)
    parser.add_argument(
        "--profile", action="append", help="Profile name; repeat for several"
    )
    parser.add_argument(
        "--no-disturbances", action="store_true", help="Skip the disturbance suite"
    )
    parser.add_argument(
        "--update-baseline",
        action="store_true",
        help=f"Save these results as the baseline in {BASELINE_FILE.name}",
    )
    parser.add_argument(
        "--baseline",
        type=Path,
        default=BASELINE_FILE,
        help=f"Baseline file (default: tools/{BASELINE_FILE.name})",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=max(1, min(4, os.cpu_count() or 1)),
        help="Preview workers to run at once (default: %(default)s)",
    )
    parser.add_argument("--output", type=Path, help="Save every number as JSON")
    parser.add_argument("--raw-dir", type=Path, help="Save raw preview results here")
    args = parser.parse_args()

    profiles = load_profiles()
    if args.case:
        wanted = [parse_case(text, profiles) for text in args.case]
    else:
        autos = args.auto or sorted(
            p.stem
            for p in (ROOT / "comp-bot/src/main/java/frc/robot/autos").glob("*.java")
            if re.search(r"\bextends\s+TrailblazerAuto<", p.read_text())
        ) + list(SEQUENCES)
        robots = args.robot or ROBOTS
        names = args.profile or list(profiles)
        for name in names:
            if name not in profiles:
                parser.error(f"unknown profile {name!r}")
        disturbances = [] if args.no_disturbances else DISTURBANCES
        wanted = []
        for a in autos:
            for side in ALLIANCES:
                for r in robots:
                    for name in names:
                        if r in profiles[name][1]:
                            wanted.append((a, side, r, name, "none"))
                    # Disturbances run on the robot's own profile only.
                    if "default" in names:
                        wanted += [(a, side, r, "default", d) for d in disturbances]
                        starts = [] if args.no_disturbances else list(WHEEL_STARTS)
                        if a in SEQUENCES and starts:
                            starts += SEQUENCE_STARTS
                        wanted += [(a, side, r, "default", d) for d in starts]

    started = time.monotonic()
    if args.raw_dir:
        args.raw_dir.mkdir(parents=True, exist_ok=True)
    baseline_name = str(args.baseline)
    stored = load_baseline(args.baseline)
    before = {c: stored[case_id(c)] for c in wanted if case_id(c) in stored}
    after = run_cases(wanted, profiles, args.raw_dir, args.jobs)

    print(f"\nBaseline: {baseline_name}\n")
    print(
        "| Case | Inputs | " + " | ".join(METRICS[n][0] for n in REPORT) + " | Result |"
    )
    print("|---|---|" + "---:|" * len(REPORT) + "---|")
    flagged = []
    report = []
    for case in wanted:
        old, new = before.get(case), after.get(case)
        names = DISTURBED_METRICS if case[4] in DISTURBANCES else list(METRICS)
        if new is None or "failure" in new:
            status = f"FAILED: {(new or {}).get('failure', 'not run')}"
            bad = []
        elif old is None:
            status = "NEW (no baseline)"
            bad = []
        else:
            bad = regressions(old, new, names)
            status = (
                "REGRESSED: "
                + ", ".join(f"{METRICS[n][0]} {fmt(b)} -> {fmt(a)}" for n, b, a in bad)
                if bad
                else "ok"
            )
        if new and new.get("errors") and "failure" not in new:
            status += f" (errors: {', '.join(new['errors'])})"
        cells = []
        for name in REPORT:
            value = (new or {}).get(name)
            if value is None:
                cells.append("-")
            elif old is not None and name in old:
                cells.append(f"{fmt(value)} ({value - old[name]:+.3f})")
            else:
                cells.append(fmt(value))
        print(
            f"| {case_id(case)} | {profiles[case[3]][2]} | "
            + " | ".join(cells)
            + f" | {status} |"
        )
        if bad or status.startswith("FAILED"):
            flagged.append((case, status))
        report.append(
            {
                "case": case_id(case),
                "auto": case[0],
                "alliance": case[1],
                "robot": case[2],
                "profile": case[3],
                "disturbance": case[4],
                "request": profiles[case[3]][0],
                "before": old,
                "after": new,
                "regressions": [n for n, _, _ in bad],
                "status": status,
            }
        )

    if flagged:
        print("\nFlagged cases. Repeat one with:")
        for case, status in flagged:
            print(f"  python3 tools/compare_tb3.py --case {case_id(case)}  # {status}")
    print(
        f"\n{len(wanted)} cases, {len(flagged)} flagged, "
        f"{sum(1 for c in wanted if c not in before)} without a baseline. "
        f"Elapsed: {time.monotonic() - started:.1f}s. "
        "Drive time covers driving segments, not shooting waits."
    )
    if args.output:
        args.output.write_text(
            json.dumps({"baseline": baseline_name, "rows": report}, indent=2) + "\n"
        )
    if args.update_baseline:
        stored = load_baseline(args.baseline)
        filtered = args.case or args.auto or args.robot or args.profile
        if not filtered and not args.no_disturbances:
            stored = {}  # A full run drops cases that no longer exist.
        for case in wanted:
            row = after.get(case)
            if row is not None and "failure" not in row:
                stored[case_id(case)] = baseline_row(row)
        save_baseline(args.baseline, stored)
        print(f"Saved {len(stored)} baselines to {args.baseline}")
        return 0
    return 1 if flagged else 0


if __name__ == "__main__":
    sys.exit(main())
