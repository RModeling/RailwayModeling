"""Precise shared-Ls runtime with route-global boundary-blind 50/20 m surveys.

Short segments receive deterministic, seed-randomized interior observations.
The supplemental locations are deliberately not fixed fractions so they cannot
become a synthetic boundary-phase shortcut during stage-1 training.
"""
from __future__ import annotations

import hashlib
import math
import random
from typing import Any, Mapping

import torch

from . import cm3_route_specs_runtime_v7_precise_shared_ls as _v7

_v6 = _v7._v6

RUNTIME_VERSION = _v7.RUNTIME_VERSION
BASE_RUNTIME_SHA256 = _v7.BASE_RUNTIME_SHA256
PRECISE_COORDINATE_POLICY = _v7.PRECISE_COORDINATE_POLICY
SHARED_LS_POLICY = _v7.SHARED_LS_POLICY
INTERNAL_CURVE_STEP_M = _v7.INTERNAL_CURVE_STEP_M
GLOBAL_SURVEY_POLICY = "route_global_boundary_blind_5020_internal2_seeded_v1"
INTERIOR_SUPPORT_POLICY = "seeded_stratified_maximin_internal2_v1"

RouteGeometry = _v7.RouteGeometry
geometry_from_spec = _v7.geometry_from_spec
raw_segment_support = _v7.raw_segment_support
_points_from_mileages = _v7._points_from_mileages
_labels_and_curvature = _v7._labels_and_curvature
_interpolate_polyline = _v7._interpolate_polyline
_window_starts = _v7._window_starts
_observation_settings = _v7._observation_settings
_sampling_fractions = _v7._sampling_fractions
tensor_hash = _v7.tensor_hash
geometry_hash = _v7.geometry_hash
read_specs = _v7.read_specs
GEOMETRY_KEYS = _v7.GEOMETRY_KEYS
SAMPLE_KEYS = _v7.SAMPLE_KEYS
ENGINEERING_RADII_M = _v7.ENGINEERING_RADII_M
MAX_DESIGN_RADIUS_M = _v7.MAX_DESIGN_RADIUS_M
RADIUS_SAMPLING_POLICIES = _v7.RADIUS_SAMPLING_POLICIES
JOINT_GEOMETRY_FAMILIES = _v7.JOINT_GEOMETRY_FAMILIES


def _stable_int(*parts: Any) -> int:
    payload = "|".join(str(part) for part in parts).encode("utf-8")
    return int.from_bytes(hashlib.sha256(payload).digest()[:8], "big")


def _segment_index(mileage: float, breaks: torch.Tensor) -> int:
    index = int(torch.searchsorted(
        breaks, torch.tensor(mileage, dtype=torch.float64), right=True
    ))
    return min(index, int(breaks.numel()) - 1)


def _supplemental_interior_points(
    *,
    start: float,
    end: float,
    existing: list[float],
    needed: int,
    seed: int,
    segment_index: int,
) -> list[float]:
    if needed <= 0:
        return []
    length = end - start
    if not math.isfinite(length) or length <= 0.0:
        raise ValueError("segment length must be finite and positive")
    rng = random.Random(_stable_int(seed, segment_index, INTERIOR_SUPPORT_POLICY))

    # Randomized candidates avoid the fixed-fraction boundary shortcut.
    bins = 64
    candidates = [
        start + length * ((index + 0.10 + 0.80 * rng.random()) / bins)
        for index in range(bins)
    ]
    selected: list[float] = []
    for _ in range(needed):
        available = [
            value for value in candidates
            if all(abs(value - other) > 1.0e-7 for other in existing + selected)
        ]
        if not available:
            raise RuntimeError(
                f"segment {segment_index} has no distinct interior support candidate"
            )
        selected.append(max(
            available,
            key=lambda value: min(
                [value - start, end - value]
                + [abs(value - other) for other in existing + selected]
            ),
        ))
    return selected


def _global_sample_mileages(
    geometry: RouteGeometry,
    seed: int,
    *,
    line_interval_m: float = 50.0,
    curve_interval_m: float = 20.0,
) -> torch.Tensor:
    if line_interval_m <= 0.0 or curve_interval_m <= 0.0:
        raise ValueError("raw sampling intervals must be positive")
    lengths = geometry.lengths.double()
    breaks = lengths.cumsum(0)
    starts = torch.cat((torch.zeros(1, dtype=torch.float64), breaks[:-1]))
    total = float(breaks[-1])
    internal_breaks = breaks[:-1]
    rng = random.Random(int(seed) ^ 0xB0A0D4)

    def interval_at(mileage: float) -> float:
        index = _segment_index(mileage, breaks)
        return float(
            line_interval_m
            if int(geometry.segment_pattern[index]) == 0
            else curve_interval_m
        )

    position = interval_at(0.0) * (0.90 + 0.10 * rng.random())
    values = [0.0]
    while position < total - 1.0e-9:
        if position > 1.0e-8:
            values.append(float(position))
        position += interval_at(position) * (0.90 + 0.20 * rng.random())
    if total - values[-1] < 1.0:
        values[-1] = total
    else:
        values.append(total)

    values = [
        value for value in values
        if not (
            value > 1.0e-8
            and value < total - 1.0e-8
            and internal_breaks.numel()
            and bool(torch.any(torch.abs(internal_breaks - value) < 1.0e-7))
        )
    ]
    stations = torch.tensor(sorted(set(values)), dtype=torch.float64)
    support = raw_segment_support(geometry, stations)
    additions: list[float] = []
    station_values = stations.tolist()
    for index, interior_count in enumerate(support["interior_counts"].tolist()):
        needed = max(0, 2 - int(interior_count))
        if not needed:
            continue
        start, end = float(starts[index]), float(breaks[index])
        existing = [value for value in station_values if start < value < end]
        additions.extend(_supplemental_interior_points(
            start=start,
            end=end,
            existing=existing,
            needed=needed,
            seed=int(seed),
            segment_index=index,
        ))
    if additions:
        stations = torch.tensor(
            sorted(set(station_values + additions)), dtype=torch.float64
        )
    if stations.numel() < 2 or not bool(torch.all(stations[1:] > stations[:-1])):
        raise RuntimeError("blind 50/20 stations are not strictly increasing")
    if internal_breaks.numel() and bool(torch.any(
        torch.min(
            torch.abs(stations[:, None] - internal_breaks[None, :]), dim=0
        ).values < 1.0e-7
    )):
        raise RuntimeError("internal design boundary leaked into blind observations")
    final_support = raw_segment_support(geometry, stations)
    if int(final_support["interior_counts"].min()) < 2:
        raise RuntimeError("blind schedule lacks two strict interior points per segment")
    return stations


def _raw_sample_mileages_for_spec(
    spec: Mapping[str, Any],
    geometry: RouteGeometry,
    *,
    line_interval_m: float,
    curve_interval_m: float,
) -> torch.Tensor:
    return _global_sample_mileages(
        geometry,
        int(spec["observation_seed"]),
        line_interval_m=line_interval_m,
        curve_interval_m=curve_interval_m,
    )


def _global_noisy_raw_measurements(
    spec: Mapping[str, Any],
    geometry: RouteGeometry,
    settings: Mapping[str, Any],
    *,
    line_interval_m: float,
    curve_interval_m: float,
) -> dict[str, torch.Tensor]:
    raw_m = _raw_sample_mileages_for_spec(
        spec,
        geometry,
        line_interval_m=line_interval_m,
        curve_interval_m=curve_interval_m,
    )
    geometry_rng = random.Random(int(spec["geometry_seed"]) ^ 0x5EED5EED)
    start = torch.tensor(
        [geometry_rng.uniform(-1000.0, 1000.0), geometry_rng.uniform(-1000.0, 1000.0)],
        dtype=torch.float64,
    )
    clean = _points_from_mileages(
        raw_m,
        geometry,
        start,
        geometry_rng.uniform(-math.pi, math.pi),
        internal_curve_step_m=INTERNAL_CURVE_STEP_M,
    )
    tangent = torch.empty_like(clean)
    tangent[1:-1] = clean[2:] - clean[:-2]
    tangent[0] = clean[1] - clean[0]
    tangent[-1] = clean[-1] - clean[-2]
    tangent = tangent / tangent.norm(dim=1, keepdim=True).clamp_min(1.0e-12)
    normal = torch.stack((-tangent[:, 1], tangent[:, 0]), dim=1)
    generator = torch.Generator(device="cpu").manual_seed(int(spec["observation_seed"]))
    noise = torch.randn(raw_m.numel(), generator=generator, dtype=torch.float32)
    noise = noise * float(settings["noise_sigma_m"])
    observed = (clean + normal * noise.double()[:, None]).contiguous()
    if bool(settings["missing"]) or bool(settings["irregular"]):
        raise ValueError("blind 50/20 training forbids observation stress")
    support = raw_segment_support(geometry, raw_m)
    labels, _ = _labels_and_curvature(raw_m, geometry)
    return {
        "anchor_station_m": raw_m,
        "anchor_points_clean": clean,
        "anchor_points_observed": observed,
        "anchor_normal_noise_m": noise,
        "anchor_missing_mask": torch.zeros_like(raw_m, dtype=torch.bool),
        "raw_station_m": raw_m,
        "raw_points": observed,
        "raw_labels": labels,
        "raw_segment_point_counts": support["counts"],
        "raw_segment_interior_point_counts": support["interior_counts"],
    }


_v7._noisy_raw_measurements = _global_noisy_raw_measurements


def generate_route(spec: Mapping[str, Any], **kwargs: Any) -> dict[str, Any]:
    if spec.get("global_survey_policy") != GLOBAL_SURVEY_POLICY:
        raise ValueError("spec does not declare the v11 blind survey policy")
    sample = _v7.generate_route(spec, **kwargs)
    sample["global_survey_policy"] = GLOBAL_SURVEY_POLICY
    sample["interior_support_policy"] = INTERIOR_SUPPORT_POLICY
    sample["observation_flow"] = (
        "noisy_50m_20m_boundary_blind_raw_measurements_then_interpolation_to_10m_grid"
    )
    return sample


def batch_from_specs(
    specs: list[Mapping[str, Any]],
    *,
    output_points: int,
    device: torch.device | str = "cpu",
    **kwargs: Any,
) -> dict[str, Any]:
    samples = [generate_route(spec, output_points=output_points, **kwargs) for spec in specs]
    keys = ("points", "labels", "fractions", "boundary_fraction", "total_m",
            "lengths", "radii", "signs")
    return {
        key: torch.stack([sample[key] for sample in samples]).to(device)
        for key in keys
    }
