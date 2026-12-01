"""Deterministic runtime for bounded engineering-radius ``cm3_route_specs_v5``.

Geometry and observation randomness are deliberately separated.  Every route
is generated on CPU from generators local to the route, so DataLoader worker
order and the process-global RNG state cannot change a sample.
"""

from __future__ import annotations

import hashlib
import json
import math
import random
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

import torch

from .cm3_observation_policy import (
    HIGH_PRECISION_POLICY, NOISE_ONLY_POLICY, REGULAR_SIGMA_RANGE_M,
    noise_only_sigma_range_m, resolve_observation_policy,
)
from .cm3_geometry_policy import (
    RESOLVABLE_GEOMETRY, MINIMUM_STRAIGHT_M, SHORT_PROFILE_RANGE_M,
    SHORT_PATTERN_RANGE_M, resolve_geometry_policy, verify_geometry_grid,
)


RUNTIME_VERSION = 5
BOUNDARY_NAMES = ("ZH", "HY", "YH", "HZ")
GEOMETRY_KEYS = ("lengths", "radii", "signs", "boundary_fraction")
SAMPLE_KEYS = GEOMETRY_KEYS + ("fractions", "points", "labels")
ENGINEERING_RADII_M = (
    300, 350, 500, 700, 800, 1000, 1200, 1400, 1600,
    2000, 2200, 2500, 3000, 3500, 4000, 4500, 5000,
)
RADIUS_SAMPLING_POLICIES = (
    "legacy_uniform_v5",
    "mid_focus_v1",
    "small_radius_focus_v2",
)
MAX_DESIGN_RADIUS_M = 5000.0
HIGH_RADIUS_FLOOR_M = 4000.0

# The probabilities are pre-override draws. Speed/minimum-radius constraints
# and explicit high-radius difficulty units shift the realized distribution;
# the dataset audit records the final, physically generated proportions.
SMALL_RADIUS_FOCUS_BANDS = (
    (500.0, 600.0, 0.007),
    (600.0, 1000.0, 0.4142),
    (1000.0, 1500.0, 0.3949),
    (1500.0, 5000.000001, 0.1839),
)


def _log_uniform(rng: random.Random, low: float, high: float) -> float:
    return math.exp(rng.uniform(math.log(low), math.log(high)))


def _weighted_anchor(rng: random.Random, candidates: list[float], policy: str) -> float:
    if policy == "legacy_uniform_v5" or len(candidates) <= 1:
        return rng.choice(candidates)
    # Keep the engineering anchors and their legal lower bound, but make the
    # two underrepresented mid-radius bands more likely.  This is a sampling
    # prior, not a continuous-radius replacement.
    weights = []
    for radius in candidates:
        if 600.0 <= radius < 1000.0:
            weights.append(4.0)
        elif 1000.0 <= radius < 1500.0:
            weights.append(3.0)
        elif radius < 600.0:
            weights.append(2.0)
        else:
            weights.append(1.0)
    return rng.choices(candidates, weights=weights, k=1)[0]


def _small_radius_focus_radius(rng: random.Random, minimum: float) -> float:
    eligible = [
        (low, high, weight)
        for low, high, weight in SMALL_RADIUS_FOCUS_BANDS
        if max(low, minimum) < min(high, MAX_DESIGN_RADIUS_M + 1.0e-6)
        and any(max(low, minimum) <= radius < high for radius in ENGINEERING_RADII_M)
    ]
    low, high, _weight = rng.choices(
        eligible, weights=[item[2] for item in eligible], k=1
    )[0]
    candidates = [
        float(radius) for radius in ENGINEERING_RADII_M
        if max(low, minimum) <= radius < high
    ]
    anchor = rng.choice(candidates)
    # Five- and ten-percent buffers retain meaningful variation around the
    # recommended engineering values without allowing cross-bin leakage.
    spread = 0.05 if rng.random() < 0.70 else 0.10
    lower = max(minimum, low, anchor * (1.0 - spread))
    upper = min(MAX_DESIGN_RADIUS_M, high - 1.0e-6, anchor * (1.0 + spread))
    if upper <= lower:
        return lower
    return rng.uniform(lower, upper)


def _engineering_radius(
    rng: random.Random, minimum: float, *, high_radius: bool = False,
    sampling_policy: str = "legacy_uniform_v5",
) -> float:
    if sampling_policy not in RADIUS_SAMPLING_POLICIES:
        raise ValueError(f"unknown radius sampling policy: {sampling_policy}")
    if minimum > MAX_DESIGN_RADIUS_M:
        raise ValueError(f"minimum radius exceeds the dataset cap: {minimum}")
    candidates = [
        radius for radius in ENGINEERING_RADII_M
        if radius >= minimum and (not high_radius or radius >= HIGH_RADIUS_FLOOR_M)
    ]
    if not candidates:
        raise ValueError(f"no eligible engineering radius for {minimum}")
    if sampling_policy == "small_radius_focus_v2" and not high_radius:
        return _small_radius_focus_radius(rng, minimum)
    draw = rng.random()
    if sampling_policy == "mid_focus_v1":
        # Wider buffers avoid an artificial pile-up at exact nominal values.
        primary_spread, secondary_spread = 0.05, 0.10
    else:
        primary_spread, secondary_spread = 0.015, 0.05
    if draw < 0.65:
        anchor = _weighted_anchor(rng, candidates, sampling_policy)
        spread = primary_spread
    elif draw < 0.90:
        anchor = _weighted_anchor(rng, candidates, sampling_policy)
        spread = secondary_spread
    else:
        low = max(minimum, HIGH_RADIUS_FLOOR_M) if high_radius else minimum
        return rng.uniform(low, MAX_DESIGN_RADIUS_M)
    return rng.uniform(
        max(minimum, anchor * (1.0 - spread)),
        min(MAX_DESIGN_RADIUS_M, anchor * (1.0 + spread)),
    )


def _hard_indices(unit_count: int, placement: str, seed: int) -> list[int]:
    count = max(1, int(math.ceil(unit_count * 0.25)))
    if placement == "clustered":
        start = seed % max(1, unit_count - count + 1)
        return list(range(start, start + count))
    if count == 1:
        return [seed % unit_count]
    return sorted({round(index * (unit_count - 1) / (count - 1)) for index in range(count)})


def _composition_signs(
    unit_count: int,
    pattern: str,
    rng: random.Random,
) -> list[float]:
    first = -1.0 if rng.random() < 0.5 else 1.0
    if pattern in {"same_direction", "consecutive_large_radius"}:
        return [first] * unit_count
    if pattern in {"alternating_direction", "local_s_curve"}:
        signs = [first if index % 2 == 0 else -first for index in range(unit_count)]
        if pattern == "local_s_curve" and unit_count >= 4:
            start = rng.randrange(0, unit_count - 2)
            signs[start : start + 3] = [first, -first, first]
        return signs
    signs = [first]
    for _ in range(1, unit_count):
        signs.append(signs[-1] if rng.random() < 0.45 else -signs[-1])
    return signs


def _shorten_adjacent_line(
    lines: list[float],
    unit_index: int,
    rng: random.Random,
    low: float,
    high: float,
) -> None:
    """Shorten an inter-unit line, or an end line for a one-unit route."""
    if len(lines) == 2:
        endpoint = 0 if rng.random() < 0.5 else 1
        lines[endpoint] = rng.uniform(low, high)
        return
    line_index = min(max(unit_index + 1, 1), len(lines) - 2)
    lines[line_index] = rng.uniform(low, high)


@dataclass(frozen=True)
class RouteGeometry:
    lengths: torch.Tensor
    radii: torch.Tensor
    signs: torch.Tensor
    segment_pattern: torch.Tensor
    boundary_fraction: torch.Tensor
    total_m: float
    hard_unit_indices: tuple[int, ...]


def geometry_from_spec(spec: Mapping[str, Any]) -> RouteGeometry:
    """Create deterministic physical parameters using only ``geometry_seed``."""
    geometry_policy = resolve_geometry_policy(spec)
    unit_count = int(spec["unit_count"])
    maximum_units = int(spec.get("max_units", max(unit_count, 50)))
    if not 1 <= unit_count <= maximum_units:
        raise ValueError(f"unit_count outside declared 1..{maximum_units}: {unit_count}")
    rng = random.Random(int(spec["geometry_seed"]))
    profile = str(spec["difficulty_profile"])
    pattern = str(spec["composition_pattern"])
    minimum_radius = float(spec["minimum_design_radius_m"])
    radius_sampling_policy = str(spec.get("radius_sampling_policy", "legacy_uniform_v5"))
    if radius_sampling_policy not in RADIUS_SAMPLING_POLICIES:
        raise ValueError(f"unknown radius sampling policy: {radius_sampling_policy}")
    if spec.get("schema_version") != RUNTIME_VERSION:
        raise ValueError("v5 runtime requires v5 specs")
    scenario = spec.get("operating_scenario")
    special = scenario in {"low_speed_special_300", "low_speed_special_350"}
    if special:
        expected = (40, 300.0) if scenario == "low_speed_special_300" else (40, 350.0)
        if (int(spec["design_speed_kmh"]), minimum_radius) != expected or not spec["difficult_terrain"] or spec.get("small_radius_unit_count") != 1:
            raise ValueError("invalid low-speed radius scenario")
    elif (scenario != "conventional_mainline"
          or minimum_radius < 500.0 or spec.get("small_radius_unit_count") != 0):
        raise ValueError("invalid conventional radius scenario")
    background_minimum_radius = max(500.0, minimum_radius)
    hard = _hard_indices(
        unit_count,
        str(spec.get("hard_unit_placement", "distributed")),
        int(spec["geometry_seed"]),
    )
    hard_set = set(hard)

    lines = [_log_uniform(rng, 120.0, 1800.0) for _ in range(unit_count + 1)]
    lines[0] = _log_uniform(rng, 320.0, 3200.0)
    lines[-1] = _log_uniform(rng, 240.0, 2600.0)
    spirals = [_log_uniform(rng, 35.0, 320.0) for _ in range(unit_count)]
    circles = [_log_uniform(rng, 60.0, 1100.0) for _ in range(unit_count)]
    radii = [_engineering_radius(
        rng, background_minimum_radius, sampling_policy=radius_sampling_policy
    ) for _ in range(unit_count)]

    if pattern == "consecutive_large_radius":
        start = int(spec["geometry_seed"]) % max(1, unit_count - max(2, unit_count // 4) + 1)
        stop = min(unit_count, start + max(2, unit_count // 4))
        for index in range(start, stop):
            radii[index] = _engineering_radius(
                rng, minimum_radius, high_radius=True,
                sampling_policy=radius_sampling_policy,
            )
    if pattern == "large_radius_short_straight":
        for index in hard:
            radii[index] = _engineering_radius(
                rng, minimum_radius, high_radius=True,
                sampling_policy=radius_sampling_policy,
            )
            bounds = SHORT_PATTERN_RANGE_M if geometry_policy == RESOLVABLE_GEOMETRY else (8.0, 45.0)
            _shorten_adjacent_line(lines, index, rng, *bounds)

    if profile in {"weak_curvature_large_radius", "multi_factor_hard"}:
        for index in hard:
            radii[index] = _engineering_radius(rng, minimum_radius, high_radius=True)
    elif profile == "ood_radius_high":
        for index in hard:
            radii[index] = rng.uniform(max(minimum_radius, 4500.0), MAX_DESIGN_RADIUS_M)
    elif profile == "ood_radius_low":
        for index in hard:
            radii[index] = rng.uniform(background_minimum_radius, min(MAX_DESIGN_RADIUS_M, 1.08 * background_minimum_radius))

    if profile in {"short_straight_near_boundary", "multi_factor_hard"}:
        for index in hard:
            bounds = SHORT_PROFILE_RANGE_M if geometry_policy == RESOLVABLE_GEOMETRY else (6.0, 35.0)
            _shorten_adjacent_line(lines, index, rng, *bounds)

    if special:
        # Apply after difficulty overrides so every marked route retains its small curve.
        small_rng = random.Random(int(spec["geometry_seed"]) ^ 0x350350)
        index = small_rng.randrange(unit_count)
        radii[index] = small_rng.uniform(minimum_radius, minimum_radius * 1.05)
        spirals[index] = min(spirals[index], 90.0)
        circles[index] = min(circles[index], radii[index] * math.radians(70.0) - spirals[index])

    signs = _composition_signs(unit_count, pattern, rng)
    values: list[float] = []
    for index in range(unit_count):
        values.extend((lines[index], spirals[index], circles[index], spirals[index]))
    values.append(lines[-1])
    lengths = torch.tensor(values, dtype=torch.float32)
    if geometry_policy == RESOLVABLE_GEOMETRY and float(lengths[::4].min()) < MINIMUM_STRAIGHT_M:
        raise RuntimeError("geometry branch generated a straight below the declared minimum")
    radius_tensor = torch.tensor(radii, dtype=torch.float32)
    sign_tensor = torch.tensor(signs, dtype=torch.float32)
    segment_pattern = torch.tensor(([0, 1, 2, 3] * unit_count) + [0], dtype=torch.long)
    total = float(lengths.sum().item())
    boundary_fraction = lengths.cumsum(0)[:-1] / max(total, 1.0e-8)
    return RouteGeometry(
        lengths=lengths,
        radii=radius_tensor,
        signs=sign_tensor,
        segment_pattern=segment_pattern,
        boundary_fraction=boundary_fraction,
        total_m=total,
        hard_unit_indices=tuple(hard),
    )


def _observation_settings(spec: Mapping[str, Any], rng: random.Random) -> dict[str, Any]:
    policy = resolve_observation_policy(spec)
    if policy == NOISE_ONLY_POLICY:
        return dict(
            noise_sigma_m=rng.uniform(*noise_only_sigma_range_m(spec)),
            irregular=False,
            missing=False,
        )
    if policy == HIGH_PRECISION_POLICY:
        # All allocation strata use the existing regular observation envelope.
        # Geometry profiles still control curvature/short-straight composition.
        return dict(noise_sigma_m=rng.uniform(*REGULAR_SIGMA_RANGE_M),
                    irregular=False, missing=False)
    profile = str(spec["difficulty_profile"])
    settings: dict[str, Any] = {
        "noise_sigma_m": rng.uniform(0.0005, 0.006),
        "irregular": False,
        "missing": False,
    }
    if profile == "short_straight_near_boundary":
        settings["noise_sigma_m"] = rng.uniform(0.002, 0.012)
    elif profile == "high_noise_sparse_local_missing":
        settings.update(noise_sigma_m=rng.uniform(0.012, 0.030), irregular=True, missing=True, missing_width_cap_m=120.0)
    elif profile == "multi_factor_hard":
        settings.update(noise_sigma_m=rng.uniform(0.015, 0.035), irregular=True, missing=True, missing_width_cap_m=120.0)
    elif profile == "ood_noise_high":
        settings["noise_sigma_m"] = rng.uniform(0.045, 0.080)
    elif profile == "ood_sampling_sparse":
        settings["irregular"] = True
    elif profile == "ood_missing_block":
        settings.update(missing=True, missing_width_cap_m=240.0)
    return settings


def _missing_interval_m(
    total_m: float,
    settings: Mapping[str, Any],
    observation_seed: int,
) -> tuple[float, float]:
    """Use one physical gap for the full route and every decoder window."""
    generator = torch.Generator(device="cpu")
    generator.manual_seed(int(observation_seed) ^ 0xA11CE)
    centre_fraction = 0.15 + 0.70 * float(torch.rand((), generator=generator, dtype=torch.float64))
    width_fraction = 0.025 + 0.065 * float(torch.rand((), generator=generator, dtype=torch.float64))
    width_m = min(width_fraction * float(total_m), float(settings.get("missing_width_cap_m", 120.0)))
    centre_m = centre_fraction * float(total_m)
    left_m = max(0.01 * float(total_m), centre_m - 0.5 * width_m)
    right_m = min(0.99 * float(total_m), centre_m + 0.5 * width_m)
    return left_m, right_m


def _sampling_fractions(
    count: int,
    settings: Mapping[str, Any],
    generator: torch.Generator,
    *,
    total_m: float | None = None,
    observation_seed: int | None = None,
) -> torch.Tensor:
    if count < 8:
        raise ValueError("at least 8 observation points are required")
    if bool(settings["irregular"]):
        increments = torch.rand(count - 1, generator=generator, dtype=torch.float64)
        increments = increments.square().clamp_min(1.0e-8)
        fractions = torch.cat((torch.zeros(1, dtype=torch.float64), increments.cumsum(0)))
        fractions = fractions / fractions[-1]
    else:
        fractions = torch.linspace(0.0, 1.0, count, dtype=torch.float64)
        if count > 2:
            jitter = (torch.rand(count - 2, generator=generator, dtype=torch.float64) - 0.5)
            jitter *= 0.30 / (count - 1)
            fractions[1:-1] = (fractions[1:-1] + jitter).clamp(0.0, 1.0)
            fractions = fractions.sort().values
    if bool(settings["missing"]):
        if total_m is not None and observation_seed is not None:
            left_m, right_m = _missing_interval_m(total_m, settings, observation_seed)
            left, right = left_m / total_m, right_m / total_m
        else:
            centre = 0.15 + 0.70 * float(torch.rand((), generator=generator, dtype=torch.float64))
            width = 0.025 + 0.065 * float(torch.rand((), generator=generator, dtype=torch.float64))
            left, right = max(0.01, centre - width / 2.0), min(0.99, centre + width / 2.0)
        # Warp the existing grid around the gap.  In particular, irregular
        # sampling must remain irregular after missing observations are added.
        available = 1.0 - (right - left)
        split = left / available
        fractions = torch.where(
            fractions <= split,
            fractions * available,
            right + (fractions - split) * available,
        )
    fractions[0] = 0.0
    fractions[-1] = 1.0
    return fractions.contiguous()


def _labels_and_curvature(
    mileages: torch.Tensor,
    geometry: RouteGeometry,
) -> tuple[torch.Tensor, torch.Tensor]:
    breaks = geometry.lengths.cumsum(0).contiguous()
    starts = torch.cat((torch.zeros(1), breaks[:-1]))
    index = torch.searchsorted(breaks, mileages.contiguous(), right=False).clamp(0, len(breaks) - 1)
    labels = geometry.segment_pattern[index]
    local = mileages - starts[index]
    segment_length = geometry.lengths[index].clamp_min(1.0e-6)
    unit_index = (index // 4).clamp(0, len(geometry.radii) - 1)
    inverse_radius = geometry.signs[unit_index] / geometry.radii[unit_index].clamp_min(1.0e-6)
    curvature = torch.zeros_like(mileages)
    curvature = torch.where(labels == 1, inverse_radius * (local / segment_length).clamp(0.0, 1.0), curvature)
    curvature = torch.where(labels == 2, inverse_radius, curvature)
    curvature = torch.where(labels == 3, inverse_radius * (1.0 - local / segment_length).clamp(0.0, 1.0), curvature)
    return labels.long(), curvature


def _points_from_mileages(
    mileages: torch.Tensor,
    geometry: RouteGeometry,
    start: torch.Tensor,
    theta0: float,
) -> torch.Tensor:
    midpoint = 0.5 * (mileages[1:] + mileages[:-1])
    _, curvature = _labels_and_curvature(midpoint, geometry)
    ds = (mileages[1:] - mileages[:-1]).clamp_min(1.0e-6)
    dtheta = curvature * ds
    prefix = torch.cat((torch.zeros(1), dtheta.cumsum(0)[:-1]))
    theta_mid = float(theta0) + prefix + 0.5 * dtheta
    increments = ds[:, None] * torch.stack((theta_mid.cos(), theta_mid.sin()), dim=1)
    return torch.cat((start[None], start[None] + increments.cumsum(0)), dim=0)


def _raw_sample_mileages(
    geometry: RouteGeometry,
    *,
    line_interval_m: float,
    curve_interval_m: float,
) -> torch.Tensor:
    """Return deterministic segment-aware mileage anchors before interpolation."""
    if line_interval_m <= 0.0 or curve_interval_m <= 0.0:
        raise ValueError("raw sampling intervals must be positive")
    breaks = geometry.lengths.cumsum(0)
    starts = torch.cat((torch.zeros(1, dtype=torch.float32), breaks[:-1]))
    chunks: list[torch.Tensor] = []
    for index, length in enumerate(geometry.lengths.tolist()):
        interval = line_interval_m if int(geometry.segment_pattern[index]) == 0 else curve_interval_m
        count = max(1, int(math.ceil(float(length) / interval)))
        chunk = torch.linspace(float(starts[index]), float(breaks[index]), count + 1)
        if chunks:
            chunk = chunk[1:]
        chunks.append(chunk)
    return torch.cat(chunks).contiguous()


def _interpolate_polyline(
    source_m: torch.Tensor,
    source_points: torch.Tensor,
    target_m: torch.Tensor,
) -> torch.Tensor:
    """Linearly interpolate a polyline at sorted target mileages."""
    if source_m.numel() < 2:
        raise ValueError("at least two source anchors are required")
    target = target_m.to(dtype=source_m.dtype)
    right = torch.searchsorted(source_m, target, right=False).clamp(1, source_m.numel() - 1)
    left = right - 1
    span = (source_m[right] - source_m[left]).clamp_min(1.0e-8)
    weight = ((target - source_m[left]) / span).unsqueeze(1)
    return source_points[left] + weight * (source_points[right] - source_points[left])


def raw_segment_support(geometry: RouteGeometry, station_m: torch.Tensor) -> dict[str, Any]:
    """Count distinct measured points in each closed segment, not grid points.

    Shared measured endpoints support both adjacent segments, but occur only
    once in the saved sequence. Interior counts are diagnostic, not a gate.
    """
    breaks = geometry.lengths.cumsum(0).double()
    starts = torch.cat((torch.zeros(1, dtype=torch.float64), breaks[:-1]))
    stations = station_m.double().contiguous()
    if stations.numel() < 2 or not bool(torch.all(stations[1:] > stations[:-1])):
        raise ValueError("raw measurement stations must be distinct and increasing")
    left = torch.searchsorted(stations, starts, right=False)
    right = torch.searchsorted(stations, breaks, right=True)
    counts = right - left
    interior = (torch.searchsorted(stations, breaks, right=False)
                - torch.searchsorted(stations, starts, right=True))
    return dict(counts=counts, interior_counts=interior,
                minimum_points=int(counts.min()), segments=int(counts.numel()),
                insufficient_segments=int((counts < 2).sum()))


def _noisy_raw_measurements(
    spec: Mapping[str, Any], geometry: RouteGeometry, settings: Mapping[str, Any],
    *, line_interval_m: float, curve_interval_m: float,
) -> dict[str, torch.Tensor]:
    """One route-wide observation realization, reused by every model window."""
    raw_m = _raw_sample_mileages(
        geometry, line_interval_m=line_interval_m, curve_interval_m=curve_interval_m)
    geometry_rng = random.Random(int(spec["geometry_seed"]) ^ 0x5EED5EED)
    start = torch.tensor([geometry_rng.uniform(-1000.0, 1000.0),
                          geometry_rng.uniform(-1000.0, 1000.0)], dtype=torch.float32)
    theta0 = geometry_rng.uniform(-math.pi, math.pi)
    clean = _points_from_mileages(raw_m, geometry, start, theta0)
    tangent = torch.empty_like(clean)
    tangent[1:-1] = clean[2:] - clean[:-2]
    tangent[0] = clean[1] - clean[0]
    tangent[-1] = clean[-1] - clean[-2]
    tangent = tangent / tangent.norm(dim=1, keepdim=True).clamp_min(1.0e-8)
    normal = torch.stack((-tangent[:, 1], tangent[:, 0]), dim=1)
    generator = torch.Generator(device="cpu").manual_seed(int(spec["observation_seed"]))
    noise = torch.randn(raw_m.numel(), generator=generator) * float(settings["noise_sigma_m"])
    observed = (clean + normal * noise[:, None]).contiguous()
    missing = torch.zeros_like(raw_m, dtype=torch.bool)
    if bool(settings["missing"]) and raw_m.numel() > 8:
        low, high = _missing_interval_m(geometry.total_m, settings, int(spec["observation_seed"]))
        missing = (raw_m > low) & (raw_m < high)
        missing[0] = missing[-1] = False
    support = raw_segment_support(geometry, raw_m[~missing])
    if support["insufficient_segments"]:
        raise RuntimeError("a segment has fewer than two original measured points")
    labels, _ = _labels_and_curvature(raw_m[~missing], geometry)
    return dict(anchor_station_m=raw_m, anchor_points_clean=clean,
                anchor_points_observed=observed, anchor_normal_noise_m=noise,
                anchor_missing_mask=missing, raw_station_m=raw_m[~missing].contiguous(),
                raw_points=observed[~missing].contiguous(), raw_labels=labels,
                raw_segment_point_counts=support["counts"],
                raw_segment_interior_point_counts=support["interior_counts"])


def _window_starts(total_m: float, window_length_m: float, overlap_ratio: float) -> list[float]:
    if window_length_m <= 0.0:
        raise ValueError("window_length_m must be positive")
    if not 0.0 <= overlap_ratio < 1.0:
        raise ValueError("window_overlap_ratio must be in [0, 1)")
    if total_m <= window_length_m:
        return [0.0]
    stride = window_length_m * (1.0 - overlap_ratio)
    starts = [0.0]
    while starts[-1] + window_length_m < total_m:
        candidate = starts[-1] + stride
        if candidate + window_length_m >= total_m:
            break
        starts.append(candidate)
    final_start = max(0.0, total_m - window_length_m)
    if abs(starts[-1] - final_start) > 1.0e-6:
        starts.append(final_start)
    return starts


def _windowed_route(
    spec: Mapping[str, Any],
    geometry: RouteGeometry,
    settings: Mapping[str, Any],
    observation_generator: torch.Generator,
    *,
    grid_interval_m: float,
    line_sampling_interval_m: float,
    curve_sampling_interval_m: float,
    window_length_m: float,
    window_overlap_ratio: float,
    window_index: int,
) -> dict[str, Any]:
    """Generate one fixed-grid local window from a full route geometry."""
    verify_geometry_grid(spec, grid_interval_m)
    ratio = window_length_m / grid_interval_m
    count_float = round(ratio)
    if abs(ratio - count_float) > 1.0e-6:
        raise ValueError("window_length_m must be an integer multiple of grid_interval_m")
    count = int(count_float) + 1
    geometry_rng = random.Random(int(spec["geometry_seed"]) ^ 0x5EED5EED)
    start = torch.tensor(
        [geometry_rng.uniform(-1000.0, 1000.0), geometry_rng.uniform(-1000.0, 1000.0)],
        dtype=torch.float32,
    )
    theta0 = geometry_rng.uniform(-math.pi, math.pi)
    raw_m = _raw_sample_mileages(
        geometry,
        line_interval_m=line_sampling_interval_m,
        curve_interval_m=curve_sampling_interval_m,
    )
    raw_points = _points_from_mileages(raw_m, geometry, start, theta0)
    anchor_station_m = raw_m.clone()
    anchor_points = raw_points.clone()
    missing_mask = torch.zeros_like(raw_m, dtype=torch.bool)
    measured = None
    if resolve_geometry_policy(spec) == RESOLVABLE_GEOMETRY:
        measured = _noisy_raw_measurements(
            spec, geometry, settings, line_interval_m=line_sampling_interval_m,
            curve_interval_m=curve_sampling_interval_m)
        # Clean points are diagnostic only. Network coordinates below are
        # interpolated from the one saved noisy raw measurement realization.
        raw_m = measured["raw_station_m"]
        raw_points = measured["anchor_points_clean"][~measured["anchor_missing_mask"]]

    # Missing-observation profiles remove interior anchors, leaving a deterministic
    # interpolation gap while preserving the fixed 10 m model grid.
    if measured is None and bool(settings["missing"]) and raw_m.numel() > 8:
        left, right = _missing_interval_m(
            geometry.total_m, settings, int(spec["observation_seed"])
        )
        keep = (raw_m <= left) | (raw_m >= right)
        keep[0] = True
        keep[-1] = True
        missing_mask = ~keep
        raw_m, raw_points = raw_m[keep], raw_points[keep]

    starts = _window_starts(geometry.total_m, window_length_m, window_overlap_ratio)
    if not 0 <= int(window_index) < len(starts):
        raise ValueError(
            f"window_index {window_index} outside 0..{len(starts) - 1} for route {spec['route_id']}"
        )
    window_start = float(starts[int(window_index)])
    local_grid = torch.arange(count, dtype=torch.float32) * float(grid_interval_m)
    absolute_grid = local_grid + window_start
    inside = absolute_grid <= float(geometry.total_m)
    clean_points = torch.empty((count, 2), dtype=torch.float32)
    if bool(inside.any()):
        clean_points[inside] = _interpolate_polyline(raw_m, raw_points, absolute_grid[inside])
    if bool((~inside).any()):
        end_point = raw_points[-1]
        if raw_points.shape[0] >= 2:
            tangent = raw_points[-1] - raw_points[-2]
        else:
            tangent = torch.tensor([math.cos(theta0), math.sin(theta0)], dtype=torch.float32)
        tangent = tangent / tangent.norm().clamp_min(1.0e-8)
        clean_points[~inside] = end_point + (absolute_grid[~inside] - float(geometry.total_m))[:, None] * tangent

    tangent = torch.empty_like(clean_points)
    tangent[1:-1] = clean_points[2:] - clean_points[:-2]
    tangent[0] = clean_points[1] - clean_points[0]
    tangent[-1] = clean_points[-1] - clean_points[-2]
    tangent = tangent / tangent.norm(dim=1, keepdim=True).clamp_min(1.0e-8)
    normal = torch.stack((-tangent[:, 1], tangent[:, 0]), dim=1)
    if measured is None:
        noise = torch.randn(count, generator=observation_generator) * float(settings["noise_sigma_m"])
        points = clean_points + normal * noise[:, None]
    else:
        points = clean_points.clone()
        points[inside] = _interpolate_polyline(
            raw_m, measured["raw_points"], absolute_grid[inside])
        # Outside-route padding uses the same clean tangent and last observed
        # endpoint; padding is never counted as measurement support.
        points[~inside] += (measured["raw_points"][-1] - raw_points[-1])
        noise = ((points - clean_points) * normal).sum(1)
    labels, _ = _labels_and_curvature(absolute_grid.clamp_max(float(geometry.total_m)), geometry)
    labels = labels.masked_fill(~inside, 0)
    absolute_boundaries = geometry.boundary_fraction * float(geometry.total_m)
    local_boundaries = (absolute_boundaries - window_start) / float(window_length_m)
    result = {
        "points": points.contiguous(),
        "labels": labels.contiguous(),
        "fractions": (local_grid / float(window_length_m)).contiguous(),
        "boundary_fraction": local_boundaries.contiguous(),
        "total_m": torch.tensor(float(window_length_m), dtype=torch.float32),
        "window_start_m": window_start,
        "window_count": len(starts),
        "station_m": absolute_grid.contiguous(),
        "inside_route_mask": inside.contiguous(),
        "anchor_station_m": anchor_station_m,
        "anchor_points_clean": anchor_points,
        "anchor_missing_mask": missing_mask,
        "normal_noise_m": noise.contiguous(),
    }
    if measured is not None:
        result.update(measured)
        result["interpolated_noise_xy_m"] = (points - clean_points).contiguous()
        result["observation_flow"] = "noisy_raw_measurements_then_interpolation_to_model_grid"
    return result


def generate_route(
    spec: Mapping[str, Any],
    *,
    output_points: int | None = None,
    grid_interval_m: float | None = None,
    line_sampling_interval_m: float = 50.0,
    curve_sampling_interval_m: float = 20.0,
    window_length_m: float | None = None,
    window_overlap_ratio: float = 0.20,
) -> dict[str, Any]:
    """Generate one deterministic route sample on CPU."""
    if spec.get("fixed_sample_path"):
        from .cm3_fixed_sample_store import load_fixed_sample

        return load_fixed_sample(
            spec, output_points=output_points, grid_interval_m=grid_interval_m,
            line_sampling_interval_m=line_sampling_interval_m,
            curve_sampling_interval_m=curve_sampling_interval_m,
            window_length_m=window_length_m,
            window_overlap_ratio=window_overlap_ratio,
        )
    geometry = geometry_from_spec(spec)
    observation_seed = int(spec["observation_seed"])
    observation_rng = random.Random(observation_seed)
    observation_generator = torch.Generator(device="cpu")
    observation_generator.manual_seed(observation_seed)
    settings = _observation_settings(spec, observation_rng)
    measured = None
    windowed = window_length_m is not None and float(window_length_m) > 0.0
    if windowed:
        if grid_interval_m is None:
            raise ValueError("grid_interval_m is required in window mode")
        expected_points = int(round(float(window_length_m) / float(grid_interval_m))) + 1
        if output_points is not None and int(output_points) != expected_points:
            raise ValueError(
                "output_points must match the fixed window grid: "
                f"got {output_points}, expected {expected_points}"
            )
        window = _windowed_route(
            spec,
            geometry,
            settings,
            observation_generator,
            grid_interval_m=float(grid_interval_m),
            line_sampling_interval_m=float(line_sampling_interval_m),
            curve_sampling_interval_m=float(curve_sampling_interval_m),
            window_length_m=float(window_length_m),
            window_overlap_ratio=float(window_overlap_ratio),
            window_index=int(spec.get("_window_index", 0)),
        )
        points = window["points"]
        labels = window["labels"]
        fractions = window["fractions"]
        boundary_fraction = window["boundary_fraction"]
        total_m = window["total_m"]
    else:
        count = int(output_points if output_points is not None else spec["num_points"])
        precise_fractions = _sampling_fractions(
            count,
            settings,
            observation_generator,
            total_m=geometry.total_m,
            observation_seed=observation_seed,
        )
        station_m = precise_fractions * geometry.total_m
        fractions = precise_fractions.float()
        mileages = station_m.float()
        geometry_rng = random.Random(int(spec["geometry_seed"]) ^ 0x5EED5EED)
        start = torch.tensor(
            [geometry_rng.uniform(-1000.0, 1000.0), geometry_rng.uniform(-1000.0, 1000.0)],
            dtype=torch.float32,
        )
        theta0 = geometry_rng.uniform(-math.pi, math.pi)
        clean_points = _points_from_mileages(mileages, geometry, start, theta0)
        tangent = torch.empty_like(clean_points)
        tangent[1:-1] = clean_points[2:] - clean_points[:-2]
        tangent[0] = clean_points[1] - clean_points[0]
        tangent[-1] = clean_points[-1] - clean_points[-2]
        tangent = tangent / tangent.norm(dim=1, keepdim=True).clamp_min(1.0e-8)
        normal = torch.stack((-tangent[:, 1], tangent[:, 0]), dim=1)
        noise = torch.randn(count, generator=observation_generator) * float(settings["noise_sigma_m"])
        points = clean_points + normal * noise[:, None]
        if resolve_geometry_policy(spec) == RESOLVABLE_GEOMETRY:
            measured = _noisy_raw_measurements(
                spec, geometry, settings, line_interval_m=line_sampling_interval_m,
                curve_interval_m=curve_sampling_interval_m)
            points = _interpolate_polyline(
                measured["raw_station_m"], measured["raw_points"], mileages)
            clean_points = _interpolate_polyline(
                measured["raw_station_m"],
                measured["anchor_points_clean"][~measured["anchor_missing_mask"]], mileages)
            noise = ((points - clean_points) * normal).sum(1)
        labels, _ = _labels_and_curvature(mileages, geometry)
        boundary_fraction = geometry.boundary_fraction.contiguous()
        total_m = torch.tensor(geometry.total_m, dtype=torch.float32)

    if windowed:
        station_m = fractions.double() * float(total_m)

    result = {
        "runtime_version": RUNTIME_VERSION,
        "route_id": str(spec["route_id"]),
        "base_alignment_id": str(spec["base_alignment_id"]),
        "difficulty_profile": str(spec["difficulty_profile"]),
        "composition_pattern": str(spec["composition_pattern"]),
        "operating_scenario": str(spec["operating_scenario"]),
        "points": points.contiguous(),
        "labels": labels.contiguous(),
        "fractions": fractions.contiguous(),
        "station_m": station_m.contiguous(),
        "boundary_fraction": boundary_fraction,
        "boundary_types": torch.arange(4 * int(spec["unit_count"]), dtype=torch.long) % 4,
        "total_m": total_m,
        "lengths": geometry.lengths,
        "radii": geometry.radii,
        "signs": geometry.signs,
        "segment_pattern": geometry.segment_pattern,
        "hard_unit_indices": geometry.hard_unit_indices,
        "noise_sigma_m": float(settings["noise_sigma_m"]),
        "observation_irregular": bool(settings["irregular"]),
        "observation_missing": bool(settings["missing"]),
    }
    if windowed:
        result.update({key: value for key, value in window.items() if key not in result})
    else:
        result["station_m"] = mileages.contiguous()
        result["normal_noise_m"] = noise.contiguous()
        if measured is not None:
            result.update(measured)
            result["interpolated_noise_xy_m"] = (points - clean_points).contiguous()
            result["observation_flow"] = "noisy_raw_measurements_then_interpolation_to_model_grid"
    if "observation_policy" in spec:
        result["observation_policy"] = resolve_observation_policy(spec)
    if "geometry_policy" in spec:
        result["geometry_policy"] = resolve_geometry_policy(spec)
    return result


def batch_from_specs(
    specs: Sequence[Mapping[str, Any]],
    *,
    output_points: int,
    device: torch.device | str = "cpu",
    grid_interval_m: float | None = None,
    line_sampling_interval_m: float = 50.0,
    curve_sampling_interval_m: float = 20.0,
    window_length_m: float | None = None,
    window_overlap_ratio: float = 0.20,
) -> dict[str, Any]:
    if not specs:
        raise ValueError("spec batch is empty")
    unit_counts = {int(spec["unit_count"]) for spec in specs}
    if len(unit_counts) != 1:
        raise ValueError("a training batch must contain one unit_count so boundary tensors align")
    rows = [
        generate_route(
            spec,
            output_points=output_points,
            grid_interval_m=grid_interval_m,
            line_sampling_interval_m=line_sampling_interval_m,
            curve_sampling_interval_m=curve_sampling_interval_m,
            window_length_m=window_length_m,
            window_overlap_ratio=window_overlap_ratio,
        )
        for spec in specs
    ]
    tensor_keys = (
        "points",
        "labels",
        "fractions",
        "boundary_fraction",
        "total_m",
        "lengths",
        "radii",
        "signs",
    )
    batch = {key: torch.stack([row[key] for row in rows], dim=0).to(device) for key in tensor_keys}
    batch["boundary_types"] = rows[0]["boundary_types"].to(device)
    batch["segment_pattern"] = rows[0]["segment_pattern"].to(device)
    batch["route_ids"] = [row["route_id"] for row in rows]
    return batch


def _update_tensor_hash(digest: Any, tensor: torch.Tensor) -> None:
    value = tensor.detach().cpu().contiguous()
    digest.update(str(value.dtype).encode("ascii"))
    digest.update(json.dumps(list(value.shape), separators=(",", ":")).encode("ascii"))
    digest.update(value.numpy().tobytes())


def tensor_hash(sample: Mapping[str, Any], keys: Iterable[str] = SAMPLE_KEYS) -> str:
    digest = hashlib.sha256()
    for key in keys:
        digest.update(str(key).encode("ascii"))
        _update_tensor_hash(digest, sample[key])
    return digest.hexdigest()


def geometry_hash(sample: Mapping[str, Any]) -> str:
    return tensor_hash(sample, GEOMETRY_KEYS)


def read_specs(path: Path) -> list[dict[str, Any]]:
    with path.open("r", encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]
