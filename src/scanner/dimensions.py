import csv
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares


@dataclass(frozen=True)
class Calibration:
    side_radius_cm: float
    platform_radius_cm: float
    side_height_cm: float
    top_baseline_cm: float
    top_x_cm: float = 0.0
    top_y_cm: float = 0.0
    rotation_sign: int = 1
    side_offset_cm: float = 0.0
    side_background_cm: float | None = None
    min_strength: int = 100
    background_margin_cm: float = 2.0
    schema: int = 1

    def __post_init__(self):
        vals = [
            self.side_radius_cm,
            self.platform_radius_cm,
            self.side_height_cm,
            self.top_baseline_cm,
            self.top_x_cm,
            self.top_y_cm,
            self.side_offset_cm,
            self.background_margin_cm,
            self.min_strength,
        ]
        if self.side_background_cm is not None:
            vals.append(self.side_background_cm)
        if not np.all(np.isfinite(vals)) or self.schema != 1:
            raise ValueError("Invalid calibration values/schema")
        if not (
            0 < self.platform_radius_cm < self.side_radius_cm
            and self.side_height_cm >= 0
            and 10 <= self.top_baseline_cm <= 1200
            and self.rotation_sign in (-1, 1)
            and 0 <= self.min_strength < 65535
            and self.background_margin_cm > 0
        ):
            raise ValueError("Invalid geometry or filter parameters")
        if np.hypot(self.top_x_cm, self.top_y_cm) >= self.platform_radius_cm:
            raise ValueError("Top beam must be above the platform")
        if self.side_background_cm is not None and not 10 <= self.side_background_cm <= 1200:
            raise ValueError("Side background must be in sensor range")

    @classmethod
    def load(cls, path: Path):
        data = json.loads(path.read_text(encoding="utf-8"))
        return cls(**data)

    def save(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(asdict(self), indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )


@dataclass
class Samples:
    angle: np.ndarray
    distance: np.ndarray
    strength: np.ndarray


def load_samples(path: Path) -> tuple[dict, dict[str, Samples]]:
    if not path.is_dir():
        raise ValueError("Provide a session directory containing samples.csv and metadata.json")
    meta = json.loads((path / "metadata.json").read_text(encoding="utf-8"))
    groups: dict[str, list] = {"side": [], "top": []}
    with (path / "samples.csv").open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["sensor"] in groups:
                groups[row["sensor"]].append(
                    [
                        float(row["angle_deg_nominal"]),
                        float(row["distance_cm"]),
                        float(row["strength"]),
                    ]
                )
    result = {}
    for key, rows in groups.items():
        a = np.asarray(rows, dtype=float).reshape(-1, 3)
        if not np.all(np.isfinite(a)):
            raise ValueError(f"Non-finite samples in {key}")
        result[key] = Samples(*a.T)
    return meta, result


def valid(s: Samples, strength: int) -> np.ndarray:
    return (
        (s.distance >= 10) & (s.distance <= 1200) & (s.strength >= strength) & (s.strength < 65535)
    )


def make_calibration(
    empty: Path,
    side_radius_cm: float,
    platform_radius_cm: float,
    side_height_cm: float,
    top_x_cm: float = 0,
    top_y_cm: float = 0,
    rotation_sign: int = 1,
    side_offset_cm: float = 0,
    min_strength: int = 100,
    background_margin_cm: float = 2,
) -> Calibration:
    meta, s = load_samples(empty)
    if meta.get("state") != "complete":
        raise ValueError("Empty reference session must be complete")
    top = s["top"].distance[valid(s["top"], min_strength)]
    if len(top) < 10:
        raise ValueError("Need at least 10 valid top readings of the empty platform")
    baseline = float(np.median(top))
    if np.percentile(np.abs(top - baseline), 90) > background_margin_cm:
        raise ValueError("Empty top reference is unstable; check alignment and reflections")
    side = s["side"].distance[valid(s["side"], min_strength)]
    bg = None
    if (
        len(side) >= 10
        and np.percentile(np.abs(side - np.median(side)), 90) <= background_margin_cm
    ):
        bg = float(np.median(side))
    return Calibration(
        side_radius_cm,
        platform_radius_cm,
        side_height_cm,
        baseline,
        top_x_cm,
        top_y_cm,
        rotation_sign,
        side_offset_cm,
        bg,
        min_strength,
        background_margin_cm,
    )


def rotate(xy: np.ndarray, a: np.ndarray | float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.column_stack((xy[:, 0] * c - xy[:, 1] * s, xy[:, 0] * s + xy[:, 1] * c))


def local(points: np.ndarray, p: np.ndarray) -> np.ndarray:
    return rotate(points - p[:2], -p[4])


def signed_distance(points: np.ndarray, p: np.ndarray) -> np.ndarray:
    q = np.abs(local(points, p)) - p[2:4]
    return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(np.max(q, axis=1), 0)


def ray_ranges(angle: np.ndarray, p: np.ndarray, radius: float) -> np.ndarray:
    u = np.column_stack((np.cos(angle), -np.sin(angle)))
    origin = local(radius * u, p)
    direction = rotate(-u, -p[4])
    half_size = p[2:4]
    parallel = np.abs(direction) < 1e-10
    possible = np.all(~parallel | (np.abs(origin) <= half_size), axis=1)
    safe_direction = np.where(parallel, 1, direction)
    low = (-half_size - origin) / safe_direction
    high = (half_size - origin) / safe_direction
    near = np.where(parallel, -np.inf, np.minimum(low, high)).max(axis=1)
    far = np.where(parallel, np.inf, np.maximum(low, high)).min(axis=1)
    entry = np.maximum(near, 0)
    return np.where(possible & (far >= entry), entry, np.inf)


def angular_bins(a: np.ndarray, d: np.ndarray, size: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    deg = np.degrees(a) % 360
    keys = np.floor(deg / size).astype(int)
    out = [(np.median(deg[keys == k]), np.median(d[keys == k])) for k in np.unique(keys)]
    if not out:
        return np.array([]), np.array([])
    b, v = np.asarray(out).T
    return np.radians(b), v


def corner_radius(p: np.ndarray) -> float:
    corners = np.array([[-1, -1], [-1, 1], [1, 1], [1, -1]]) * p[2:4]
    corners = rotate(corners, p[4]) + p[:2]
    return float(np.max(np.linalg.norm(corners, axis=1)))


def fit_rectangle(
    points: np.ndarray,
    angles: np.ndarray,
    distances: np.ndarray,
    miss_angles: np.ndarray,
    c: Calibration,
    tolerance: float,
) -> np.ndarray:
    r = c.platform_radius_cm
    lower = [-r, -r, 0.25, 0.25, -2 * np.pi]
    upper = [r, r, r, r, 2 * np.pi]
    best = None
    best_score = np.inf
    for a in np.linspace(0, np.pi / 2, 18, endpoint=False):
        xy = rotate(points, -a)
        lo, hi = np.percentile(xy, [2, 98], axis=0)
        center = rotate(((hi + lo) / 2)[None, :], a)[0]
        p0 = np.clip(
            np.r_[center, (hi - lo) / 2, a], np.array(lower) + 1e-6, np.array(upper) - 1e-6
        )
        fit = least_squares(
            lambda p: signed_distance(points, p),
            p0,
            bounds=(lower, upper),
            loss="soft_l1",
            f_scale=tolerance,
            max_nfev=150,
        )
        p = fit.x
        pred = ray_ranges(angles, p, c.side_radius_cm)
        residual = np.minimum(np.abs(pred - distances), 4 * tolerance)
        miss = ray_ranges(miss_angles, p, c.side_radius_cm)
        false_hit = np.count_nonzero(np.isfinite(miss)) / max(1, len(miss))
        overflow = max(0, corner_radius(p) - r)
        score = float(np.mean(residual)) + 2 * tolerance * false_hit + overflow
        if score < best_score:
            best, best_score = p, score
    if best is None:
        raise ValueError("Rectangle fit failed")
    return best


def reconstruct(path: Path, c: Calibration, tolerance: float = 2.0) -> tuple[dict, list[dict]]:
    if not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("Fit tolerance must be positive")
    meta, samples = load_samples(path)
    if meta.get("state") != "complete" or meta.get("start", {}).get("mode") != "SCAN":
        raise ValueError("Dimensions require a complete SCAN session")
    spr = float(meta["steps_per_revolution"])
    if not np.isfinite(spr) or spr <= 0:
        raise ValueError("Invalid steps per revolution in session")
    travel = abs(meta["done"]["step"] - meta["start"]["step"]) / spr * 360
    if not np.isfinite(travel) or travel < 350:
        raise ValueError("Dimensions require approximately one full revolution or more")
    warnings = []
    result = {
        "schema": 1,
        "status": "insufficient",
        "units": "cm",
        "coordinate_frame": "platform at scan start; +X toward side sensor; +Y CCW",
        "calibration": asdict(c),
        "fit_tolerance_cm": tolerance,
        "length_cm": None,
        "width_cm": None,
        "height_cm": None,
        "center_x_cm": None,
        "center_y_cm": None,
        "orientation_deg": None,
        "volume_cm3": None,
        "diagnostics": {"travel_deg": travel},
        "warnings": warnings,
    }
    diag = result["diagnostics"]
    side = samples["side"]
    a = np.radians(side.angle * c.rotation_sign)
    d = side.distance + c.side_offset_cm
    radial = c.side_radius_cm - d
    ok = valid(side, c.min_strength) & (d > 0)
    in_disk = np.abs(radial) <= c.platform_radius_cm
    hit = ok & in_disk
    if c.side_background_cm is not None:
        hit &= side.distance < c.side_background_cm - c.background_margin_cm
        if (
            abs(c.side_radius_cm - (c.side_background_cm + c.side_offset_cm))
            <= c.platform_radius_cm
        ):
            warnings.append(
                "Empty side background lies inside the platform footprint; check beam height/alignment."
            )
    else:
        warnings.append("No stable side background; using platform footprint only.")
    miss = ok & (radial < -c.platform_radius_cm)
    aa, dd = angular_bins(a[hit], d[hit])
    ma, _ = angular_bins(a[miss], d[miss])
    points = np.column_stack(
        ((c.side_radius_cm - dd) * np.cos(aa), -(c.side_radius_cm - dd) * np.sin(aa))
    )
    raw_points = np.column_stack((radial * np.cos(a), -radial * np.sin(a)))
    records = [
        {
            "sensor": "side",
            "angle_deg": float(np.degrees(a[i])),
            "distance_cm": float(side.distance[i]),
            "strength": int(side.strength[i]),
            "x_cm": float(raw_points[i, 0]),
            "y_cm": float(raw_points[i, 1]),
            "z_cm": c.side_height_cm,
            "classification": "candidate" if hit[i] else ("background" if miss[i] else "rejected"),
        }
        for i in range(len(a))
    ]
    top = samples["top"]
    ta = np.radians(top.angle * c.rotation_sign)
    txy = rotate(np.tile([c.top_x_cm, c.top_y_cm], (len(ta), 1)), -ta)
    height = c.top_baseline_cm - top.distance
    top_valid = valid(top, c.min_strength)
    top_records = [
        {
            "sensor": "top",
            "angle_deg": float(np.degrees(ta[i])),
            "distance_cm": float(top.distance[i]),
            "strength": int(top.strength[i]),
            "x_cm": float(txy[i, 0]),
            "y_cm": float(txy[i, 1]),
            "z_cm": float(height[i]),
            "classification": "unclassified" if v else "rejected",
        }
        for i, v in enumerate(top_valid)
    ]
    records.extend(top_records)
    coverage = len(np.unique(np.floor(np.degrees(a) % 360 / 10)))
    diag.update(
        side_total=len(a),
        side_candidates=int(np.count_nonzero(hit)),
        side_angle_bins=len(aa),
        side_miss_bins=len(ma),
        side_10deg_sectors=coverage,
    )
    if coverage < 32:
        warnings.append("Large gaps in recorded side angles; check UART and motor synchronization.")
        return result, records
    if len(aa) < 16:
        warnings.append("Too few side angle bins for a rectangle fit.")
        return result, records
    p = fit_rectangle(points, aa, dd, ma, c, tolerance)
    pred = ray_ranges(aa, p, c.side_radius_cm)
    err = np.abs(pred - dd)
    inlier = err <= tolerance
    local_points = local(points, p)
    edge_dist = np.column_stack(
        (
            np.abs(local_points[:, 0] - p[2]),
            np.abs(local_points[:, 0] + p[2]),
            np.abs(local_points[:, 1] - p[3]),
            np.abs(local_points[:, 1] + p[3]),
        )
    )
    edge = np.argmin(edge_dist, axis=1)
    counts, spans = [], []
    for i in range(4):
        along = local_points[inlier & (edge == i), 1 if i < 2 else 0]
        counts.append(len(along))
        spans.append(float(np.ptp(along) / (2 * p[3 if i < 2 else 2])) if len(along) > 1 else 0.0)
    miss_conflict = (
        float(np.mean(np.isfinite(ray_ranges(ma, p, c.side_radius_cm)))) if len(ma) else 0.0
    )
    max_corner = corner_radius(p)
    inlier_fraction = float(np.mean(inlier))
    finite_errors = err[np.isfinite(err)]
    diag.update(
        side_inlier_fraction=inlier_fraction,
        edge_bins=counts,
        edge_span_fraction=spans,
        miss_conflict_fraction=miss_conflict,
        median_ray_error_cm=float(np.median(finite_errors)) if len(finite_errors) else None,
        max_corner_radius_cm=max_corner,
    )
    if (
        min(counts) < 3
        or min(spans) < 0.20
        or inlier_fraction < 0.65
        or miss_conflict > 0.20
        or max_corner > c.platform_radius_cm + tolerance
    ):
        warnings.append(
            "Rectangle not sufficiently supported by four faces / first-return consistency / platform bounds."
        )
        return result, records
    if p[2] < p[3]:
        p = p[[0, 1, 3, 2, 4]]
        p[4] += np.pi / 2
    length, width = float(2 * p[2]), float(2 * p[3])
    result.update(
        status="partial",
        length_cm=length,
        width_cm=width,
        center_x_cm=float(p[0]),
        center_y_cm=float(p[1]),
        orientation_deg=float(np.degrees(p[4]) % 180),
    )
    if length - width <= 2 * tolerance:
        warnings.append("Near-square footprint: long-axis orientation is ambiguous.")
    raw_pred = ray_ranges(a, p, c.side_radius_cm)
    for i in np.flatnonzero(hit):
        records[i]["classification"] = (
            "side_inlier" if abs(raw_pred[i] - d[i]) <= tolerance else "side_outlier"
        )
    interior = np.min(p[2:4] - np.abs(local(txy, p)), axis=1) >= max(0.5, tolerance / 2)
    top_ok = top_valid & interior
    elevated = top_ok & (height > c.background_margin_cm) & (height >= c.side_height_cm - tolerance)
    vals = height[elevated]
    for i in np.flatnonzero(top_ok):
        top_records[i]["classification"] = "top_candidate" if elevated[i] else "top_inconsistent"
    diag.update(
        top_total=len(ta), top_interior_valid=int(np.count_nonzero(top_ok)), top_elevated=len(vals)
    )
    if len(vals) < 10 or len(vals) < 0.6 * np.count_nonzero(top_ok):
        warnings.append(
            "No reliable top-surface readings: height and volume unavailable. Check beam placement."
        )
        return result, records
    h = float(np.median(vals))
    spread = float(np.percentile(np.abs(vals - h), 90))
    diag["top_p90_deviation_cm"] = spread
    if spread > tolerance:
        warnings.append("Top height readings are inconsistent; height and volume unavailable.")
        return result, records
    for i in np.flatnonzero(elevated):
        top_records[i]["classification"] = (
            "top_inlier" if abs(height[i] - h) <= tolerance else "top_outlier"
        )
    result.update(status="ok", height_cm=h, volume_cm3=length * width * h)
    return result, records


def save_result(path: Path, result: dict, points: list[dict]) -> None:
    (path / "dimensions.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    with (path / "points.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(
            f,
            fieldnames=[
                "sensor",
                "angle_deg",
                "distance_cm",
                "strength",
                "x_cm",
                "y_cm",
                "z_cm",
                "classification",
            ],
        )
        w.writeheader()
        w.writerows(points)
