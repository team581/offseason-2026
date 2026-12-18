"""Builds vision replay scenarios from comp match logs.

Each match log gives the robot's real motion (the logged pose, smoothed both ways) and the real
Limelight frames. Comp logs don't record wheel positions, so odometry is simulated from that motion
with drift, wheel slip and hits. Faux Spot cameras are generated on the same motion so their
errors are known exactly.

Writes one folder per match and frame source, read by VisionReplayTest:
  truth.csv      t, x, y, theta           the reference path, 250 Hz
  odometry.csv   t, x, y, theta           simulated odometry, 250 Hz
  frames.csv     one row per frame, in arrival order
  hits.csv       t, dx, dy                when odometry was knocked off the path
  meta.json

Usage: python3 -I prepare.py OUT_DIR LOG [LOG ...]
"""

import json
import math
import mmap
import os
import struct
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FIELD = os.path.join(HERE, "2026-rebuilt-welded.json")
ODOMETRY_HZ = 250

# Odometry error model. Together these drift about 5 cm per meter, the robot code's DRIFT_PER_M.
WHEEL_SCALE_STD = 0.015  # wheel radius error, fraction of distance
RANDOM_WALK_M_PER_SQRT_M = 0.01
SLIP_ACCEL_MPS2 = 8.0  # wheels slip above this acceleration (about traction limit)
SLIP_FRACTION = 0.10  # fraction of motion lost while slipping
HITS_PER_MATCH = 4
HIT_SIZE_M = (0.2, 0.4)

# Faux Spot camera model.
SPOT_FPS = 100
FOV_HALF_RAD = math.radians(35)
MAX_TAG_RANGE_M = 6.0
TAG_FACING_COS = math.cos(math.radians(70))
DROPOUT = 0.10  # frames lost to occlusion or motion blur
BIAS_SHARE = 0.8  # share of a frame's deviation that is camera bias, per axis
NOISE_SHARE = 0.25  # share that is random noise
OUTLIER_RATE = 0.003
LATENCY_MS = (10, 35)  # each camera's typical delay from capture to the robot
CLOCK_OFFSET_STD_S = 0.002  # each camera's timestamp error after time sync
CLOCK_JITTER_STD_S = 0.0005

SPOT3 = [  # spot.toml mounts: name, x, y, yaw degrees
    ("left", -0.069, 0.380, 90),
    ("right", -0.171, -0.379, -90),
    ("back", -0.318, 0.083, 180),
]
SPOT6 = [
    (
        f"cam{i}",
        0.3 * math.cos(math.radians(60 * i)),
        0.3 * math.sin(math.radians(60 * i)),
        60 * i,
    )
    for i in range(6)
]


# ---------------------------------------------------------------- log reading


def read_log(path, wanted):
    """Returns {name: (timestamps_s, raw payloads)} for entries whose name is in wanted."""
    f = open(path, "rb")
    m = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
    assert m[:6] == b"WPILOG"
    pos = 12 + struct.unpack_from("<I", m, 8)[0]
    ids = {}
    out = {name: ([], []) for name in wanted}
    n = len(m)
    while pos < n:
        b = m[pos]
        idl, szl, tsl = (b & 3) + 1, ((b >> 2) & 3) + 1, ((b >> 4) & 7) + 1
        p = pos + 1
        eid = int.from_bytes(m[p : p + idl], "little")
        p += idl
        size = int.from_bytes(m[p : p + szl], "little")
        p += szl
        ts = int.from_bytes(m[p : p + tsl], "little")
        p += tsl
        if p + size > n:
            break
        if eid == 0:
            if m[p] == 0:
                q = p + 1
                nid = struct.unpack_from("<I", m, q)[0]
                q += 4
                ln = struct.unpack_from("<I", m, q)[0]
                q += 4
                name = m[q : q + ln].decode()
                if name in out:
                    ids[nid] = name
        elif eid in ids:
            lst = out[ids[eid]]
            lst[0].append(ts / 1e6)
            lst[1].append(m[p : p + size])
        pos = p + size
    return out


def doubles(payload):
    return struct.unpack(f"<{len(payload) // 8}d", payload)


# ---------------------------------------------------------------- reference path and odometry


def smooth(values, sigma_samples):
    radius = int(4 * sigma_samples)
    k = np.exp(-0.5 * (np.arange(-radius, radius + 1) / sigma_samples) ** 2)
    k /= k.sum()
    padded = np.pad(values, radius, mode="edge")
    return np.convolve(padded, k, mode="valid")


def reference_path(log, start, end):
    ts, raw = log["/Robot/Localization/EstimatedPose"]
    ts = np.array(ts)
    poses = np.array([struct.unpack("<3d", r) for r in raw])
    t = np.arange(start, end, 1 / ODOMETRY_HZ)
    x = np.interp(t, ts, poses[:, 0])
    y = np.interp(t, ts, poses[:, 1])
    theta = np.interp(t, ts, np.unwrap(poses[:, 2]))
    # The logged pose jitters when vision corrects it. Smoothing it both ways gives a path that a
    # robot can drive, which stands in for where it really was.
    sigma = 0.08 * ODOMETRY_HZ
    return t, smooth(x, sigma), smooth(y, sigma), theta


def simulate_odometry(rng, t, x, y):
    dx, dy = np.diff(x, prepend=x[0]), np.diff(y, prepend=y[0])
    step = np.hypot(dx, dy)
    vx, vy = np.gradient(x, t), np.gradient(y, t)
    accel = np.hypot(np.gradient(smooth(vx, 25), t), np.gradient(smooth(vy, 25), t))
    scale = 1 + rng.normal(0, WHEEL_SCALE_STD)
    slipping = accel > SLIP_ACCEL_MPS2
    factor = np.where(
        slipping, scale * (1 - SLIP_FRACTION * rng.uniform(0, 1, len(t))), scale
    )
    walk = (
        rng.normal(0, 1, (len(t), 2))
        * (RANDOM_WALK_M_PER_SQRT_M * np.sqrt(step))[:, None]
    )
    ox = x[0] + np.cumsum(dx * factor + walk[:, 0])
    oy = y[0] + np.cumsum(dy * factor + walk[:, 1])
    # Hits push the robot without turning the wheels: odometry stays behind.
    speed = np.hypot(vx, vy)
    moving = np.nonzero((speed > 1.0) & (t > t[0] + 20) & (t < t[-1] - 5))[0]
    hits = []
    for i in sorted(
        rng.choice(moving, size=min(HITS_PER_MATCH, len(moving)), replace=False)
    ):
        size = rng.uniform(*HIT_SIZE_M)
        angle = rng.uniform(0, 2 * math.pi)
        hx, hy = size * math.cos(angle), size * math.sin(angle)
        ox[i:] -= hx
        oy[i:] -= hy
        hits.append((t[i], hx, hy))
    return ox, oy, hits, slipping.mean()


# ---------------------------------------------------------------- frames


def limelight_frames(log, start, end):
    frames = []
    for name in ("left", "right", "shooter"):
        ts, raw = log[f"NT:/limelight-{name}/botpose_orb_wpiblue"]
        for arrival, payload in zip(ts, raw):
            if not start <= arrival <= end:
                continue
            v = doubles(payload)
            if len(v) < 11 or v[7] < 1:
                continue
            ids = [int(v[11 + 7 * i]) for i in range(int(v[7])) if 11 + 7 * i < len(v)]
            frames.append(
                {
                    "camera": name,
                    "arrival": arrival,
                    "capture": arrival - v[6] / 1000,
                    "x": v[0],
                    "y": v[1],
                    "z": v[2],
                    "roll": math.radians(v[3]),
                    "pitch": math.radians(v[4]),
                    "yaw": math.radians(v[5]),
                    "tags": ids,
                    "distance": v[9],
                    "area": v[10],
                    "error": 1.0,
                }
            )
    frames.sort(key=lambda f: f["arrival"])
    return frames


def load_tags():
    layout = json.load(open(FIELD))
    tags = []
    for tag in layout["tags"]:
        p = tag["pose"]
        q = p["rotation"]["quaternion"]
        yaw = math.atan2(
            2 * (q["W"] * q["Z"] + q["X"] * q["Y"]), 1 - 2 * (q["Y"] ** 2 + q["Z"] ** 2)
        )
        tags.append((tag["ID"], p["translation"]["x"], p["translation"]["y"], yaw))
    return tags


def bias_field(rng):
    """A smooth random 2D field with unit variance per axis, varying over a few meters."""
    waves = []
    for _ in range(6):
        k = 2 * math.pi / rng.uniform(2, 5)
        a = rng.uniform(0, 2 * math.pi)
        waves.append(
            (
                k * math.cos(a),
                k * math.sin(a),
                rng.uniform(0, 2 * math.pi),
                rng.uniform(0, 2 * math.pi),
            )
        )
    norm = math.sqrt(2 / len(waves))

    def at(px, py, heading):
        bx = sum(math.sin(kx * px + ky * py + p1 + heading) for kx, ky, p1, _ in waves)
        by = sum(math.sin(kx * px + ky * py + p2 - heading) for kx, ky, _, p2 in waves)
        return bx * norm, by * norm

    return at


def spot_frames(rng, mounts, t, x, y, theta, tags):
    tag_xy = np.array([[tx, ty] for _, tx, ty, _ in tags])
    tag_normal = np.array([[math.cos(a), math.sin(a)] for *_, a in tags])
    tag_ids = np.array([i for i, *_ in tags])
    vx, vy = np.gradient(x, t), np.gradient(y, t)
    omega = np.gradient(theta, t)
    frames = []
    for name, mx, my, myaw in mounts:
        bias = bias_field(rng)
        latency = rng.uniform(*LATENCY_MS) / 1000
        clock_offset = rng.normal(0, CLOCK_OFFSET_STD_S)
        phase = rng.uniform(0, 1 / SPOT_FPS)
        for capture in np.arange(t[0] + phase, t[-1] - 0.1, 1 / SPOT_FPS):
            capture += rng.normal(0, 0.0003)
            i = min(int((capture - t[0]) * ODOMETRY_HZ), len(t) - 1)
            px, py, heading = x[i], y[i], theta[i]
            cos_h, sin_h = math.cos(heading), math.sin(heading)
            cam = np.array([px + mx * cos_h - my * sin_h, py + mx * sin_h + my * cos_h])
            facing = heading + math.radians(myaw)
            to_tag = tag_xy - cam
            dist = np.hypot(to_tag[:, 0], to_tag[:, 1])
            bearing = np.arctan2(to_tag[:, 1], to_tag[:, 0]) - facing
            bearing = (bearing + np.pi) % (2 * np.pi) - np.pi
            faces = -(to_tag * tag_normal).sum(axis=1) > TAG_FACING_COS * dist
            visible = (
                (dist < MAX_TAG_RANGE_M) & (np.abs(bearing) < FOV_HALF_RAD) & faces
            )
            arrival = capture + latency + rng.exponential(0.004)
            reported = capture + clock_offset + rng.normal(0, CLOCK_JITTER_STD_S)
            frame = {
                "camera": name,
                "arrival": arrival,
                "capture": reported,
                "error": 1.0,
            }
            if not visible.any() or rng.uniform() < DROPOUT:
                frame.update(
                    {
                        "x": 0,
                        "y": 0,
                        "z": 0,
                        "roll": 0,
                        "pitch": 0,
                        "yaw": 0,
                        "tags": [],
                        "distance": 0,
                        "area": 0,
                    }
                )
                frames.append(frame)
                continue
            n = int(visible.sum())
            r = float(dist[visible].mean())
            std = max(0.02, 0.008 * r * r / math.sqrt(min(3, n)))
            bx, by = bias(px, py, heading)
            blur = 1 + 0.15 * abs(omega[i]) + 0.05 * math.hypot(vx[i], vy[i])
            ex = std * (BIAS_SHARE * bx + NOISE_SHARE * blur * rng.normal())
            ey = std * (BIAS_SHARE * by + NOISE_SHARE * blur * rng.normal())
            if rng.uniform() < OUTLIER_RATE:
                size, angle = rng.uniform(0.5, 1.5), rng.uniform(0, 2 * math.pi)
                ex += size * math.cos(angle)
                ey += size * math.sin(angle)
            frame.update(
                {
                    "x": px + ex,
                    "y": py + ey,
                    "z": 0,
                    "roll": 0,
                    "pitch": 0,
                    "yaw": heading + rng.normal(0, math.radians(1)),
                    "tags": [int(v) for v in tag_ids[visible]],
                    "distance": r,
                    "area": 0.01,
                }
            )
            frames.append(frame)
    frames.sort(key=lambda f: f["arrival"])
    return frames


# ---------------------------------------------------------------- output


def write_scenario(folder, t, path, odometry, frames, hits, meta):
    os.makedirs(folder, exist_ok=True)
    x, y, theta = path
    ox, oy = odometry
    with open(os.path.join(folder, "truth.csv"), "w") as f:
        f.writelines(
            "{:.6f},{:.5f},{:.5f},{:.6f}\n".format(*row) for row in zip(t, x, y, theta)
        )
    with open(os.path.join(folder, "odometry.csv"), "w") as f:
        f.writelines(
            "{:.6f},{:.5f},{:.5f},{:.6f}\n".format(*row)
            for row in zip(t, ox, oy, theta)
        )
    with open(os.path.join(folder, "frames.csv"), "w") as f:
        f.writelines(
            "{},{:.6f},{:.6f},{:.5f},{:.5f},{:.5f},{:.6f},{:.6f},{:.6f},{},{:.4f},{:.5f},{:.3f}\n".format(
                fr["camera"],
                fr["arrival"],
                fr["capture"],
                fr["x"],
                fr["y"],
                fr["z"],
                fr["roll"],
                fr["pitch"],
                fr["yaw"],
                " ".join(map(str, fr["tags"])),
                fr["distance"],
                fr["area"],
                fr["error"],
            )
            for fr in frames
        )
    with open(os.path.join(folder, "hits.csv"), "w") as f:
        f.writelines("{:.6f},{:.5f},{:.5f}\n".format(*row) for row in hits)
    with open(os.path.join(folder, "meta.json"), "w") as f:
        json.dump(meta, f, indent=1)


def prepare(out_dir, log_path):
    match = os.path.basename(log_path).rsplit("_", 2)[-2:]
    match = "-".join(match).replace(".wpilog", "").upper()
    names = ["DS:enabled", "/Robot/Localization/EstimatedPose"] + [
        f"NT:/limelight-{n}/botpose_orb_wpiblue" for n in ("left", "right", "shooter")
    ]
    log = read_log(log_path, names)
    ets, eraw = log["DS:enabled"]
    on = [t for t, r in zip(ets, eraw) if r[0]]
    off = [t for t, r in zip(ets, eraw) if not r[0]]
    start = on[0] + 0.5
    end = max(
        [t for t in off if t > on[0]]
        or [log["/Robot/Localization/EstimatedPose"][0][-1]]
    )
    t, x, y, theta = reference_path(log, start, end)
    seed = zlib.crc32(match.encode())
    rng = np.random.default_rng(seed)
    ox, oy, hits, slip_share = simulate_odometry(rng, t, x, y)
    distance = float(np.hypot(np.diff(x), np.diff(y)).sum())
    final_drift = float(np.hypot(ox[-1] - x[-1], oy[-1] - y[-1]))
    tags = load_tags()
    sources = {
        "limelight": limelight_frames(log, start, end),
        "spot3": spot_frames(
            np.random.default_rng(seed + 1), SPOT3, t, x, y, theta, tags
        ),
        "spot6": spot_frames(
            np.random.default_rng(seed + 2), SPOT6, t, x, y, theta, tags
        ),
    }
    for source, frames in sources.items():
        duration = t[-1] - t[0]
        meta = {
            "match": match,
            "source": source,
            "log": os.path.basename(log_path),
            "duration_s": duration,
            "distance_m": distance,
            "frames": len(frames),
            "frames_per_s": len(frames) / duration,
            "tag_frames_per_s": sum(1 for f in frames if f["tags"]) / duration,
            "cameras": sorted({f["camera"] for f in frames}),
            "slip_share": float(slip_share),
            "hits": len(hits),
            "odometry_drift_m_per_m_without_hits": None,
        }
        write_scenario(
            os.path.join(out_dir, f"{match}_{source}"),
            t,
            (x, y, theta),
            (ox, oy),
            frames,
            hits,
            meta,
        )
        print(
            f"{match:10s} {source:9s} {duration:6.1f}s {distance:6.1f}m "
            f"{meta['frames_per_s']:6.1f} frames/s {meta['tag_frames_per_s']:6.1f} with tags "
            f"hits={len(hits)} slip={slip_share:.1%} end drift={final_drift:.2f}m",
            flush=True,
        )


if __name__ == "__main__":
    for path in sys.argv[2:]:
        prepare(sys.argv[1], path)
