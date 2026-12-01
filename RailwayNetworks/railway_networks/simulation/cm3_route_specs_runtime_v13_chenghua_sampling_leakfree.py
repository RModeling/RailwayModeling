"""Measured-phase Chenghua sampling without truth-aligned 50/20 switches."""

from __future__ import annotations

import hashlib
import json
import math
import random
from pathlib import Path
from typing import Any, Mapping, Sequence

import torch

from . import cm3_route_specs_runtime_v11_blind5020_random_internal2 as _v11

_v7 = _v11._v7
_v6 = _v11._v6

RUNTIME_VERSION = _v11.RUNTIME_VERSION
BASE_RUNTIME_SHA256 = _v11.BASE_RUNTIME_SHA256
PRECISE_COORDINATE_POLICY = _v11.PRECISE_COORDINATE_POLICY
SHARED_LS_POLICY = _v11.SHARED_LS_POLICY
INTERNAL_CURVE_STEP_M = _v11.INTERNAL_CURVE_STEP_M
GLOBAL_SURVEY_POLICY = "route_global_chenghua_empirical_phase_leakfree_internal2_seeded_v1"
INTERIOR_SUPPORT_POLICY = "measured_phase_segment_fill_internal2_v1"
OBSERVATION_FLOW = (
    "noisy_chenghua_empirical_phase_raw_measurements_then_interpolation_to_10m_grid"
)

RouteGeometry = _v11.RouteGeometry
geometry_from_spec = _v11.geometry_from_spec
raw_segment_support = _v11.raw_segment_support
_points_from_mileages = _v11._points_from_mileages
_labels_and_curvature = _v11._labels_and_curvature
_interpolate_polyline = _v11._interpolate_polyline
_window_starts = _v11._window_starts
_observation_settings = _v11._observation_settings
_sampling_fractions = _v11._sampling_fractions
tensor_hash = _v11.tensor_hash
geometry_hash = _v11.geometry_hash
read_specs = _v11.read_specs
GEOMETRY_KEYS = _v11.GEOMETRY_KEYS
SAMPLE_KEYS = _v11.SAMPLE_KEYS
ENGINEERING_RADII_M = _v11.ENGINEERING_RADII_M
MAX_DESIGN_RADIUS_M = _v11.MAX_DESIGN_RADIUS_M
RADIUS_SAMPLING_POLICIES = _v11.RADIUS_SAMPLING_POLICIES
JOINT_GEOMETRY_FAMILIES = _v11.JOINT_GEOMETRY_FAMILIES

TEMPLATE_PATH = Path(__file__).with_name("chenghua_sampling_template_v1_20261013.json")
TEMPLATE_SHA256 = '466f6a70c84b185a5f1660f19767910eaa12bc2fed1b04c3f52ef5a2f02f2a0d'
TEMPLATE = json.loads(TEMPLATE_PATH.read_text(encoding="utf-8"))
if TEMPLATE.get("format") != "chenghua_measured_mileage_sampling_template_v1":
    raise RuntimeError("incompatible Chenghua sampling template")

SHORT_GAPS_M = tuple(float(value) for value in TEMPLATE["short_gap_pool_m"])
LONG_GAPS_M = tuple(float(value) for value in TEMPLATE["long_gap_pool_m"])
BOUNDARY_TEMPLATES = {
    name: tuple(rows) for name, rows in TEMPLATE["boundary_templates"].items()
}
STRAIGHT_TEMPLATES = tuple(TEMPLATE["straight_templates"])
BOUNDARY_TYPES = ("ZH", "HY", "YH", "HZ")


def _stable_int(*parts: Any) -> int:
    payload = "|".join(str(part) for part in parts).encode("utf-8")
    return int.from_bytes(hashlib.sha256(payload).digest()[:8], "big")


def _draw(pool: Sequence[float], rng: random.Random) -> float:
    return float(pool[rng.randrange(len(pool))])


def _fill_interval(
    start: float,
    end: float,
    *,
    pool: Sequence[float],
    target_m: float,
    rng: random.Random,
) -> list[float]:
    """Return strict interior points while preserving both supplied anchors."""
    span = float(end - start)
    if span <= 1.0e-8:
        return []
    interval_count = max(1, int(round(span / target_m)))
    if interval_count == 1:
        return []
    weights = [_draw(pool, rng) for _ in range(interval_count)]
    scale = span / sum(weights)
    positions: list[float] = []
    position = start
    for weight in weights[:-1]:
        position += weight * scale
        positions.append(position)
    return positions


def _choose_boundary_anchors(
    boundaries: torch.Tensor,
    lengths: torch.Tensor,
    rng: random.Random,
) -> tuple[list[float], list[float], list[int]]:
    count = int(boundaries.numel())
    for _attempt in range(256):
        left: list[float] = []
        right: list[float] = []
        source_indices: list[int] = []
        for index, boundary in enumerate(boundaries.tolist()):
            rows = BOUNDARY_TEMPLATES[BOUNDARY_TYPES[index % 4]]
            row = rows[rng.randrange(len(rows))]
            bracket = _draw(SHORT_GAPS_M, rng)
            fraction = float(row["left_fraction"])
            left.append(boundary - fraction * bracket)
            right.append(boundary + (1.0 - fraction) * bracket)
            source_indices.append(int(row["source_index"]))
        valid = left[0] > 1.0 and right[-1] < float(lengths.sum()) - 1.0
        for segment_index in range(1, count):
            valid = valid and right[segment_index - 1] + 1.0 < left[segment_index]
        if valid:
            return left, right, source_indices
    raise RuntimeError("could not draw non-overlapping measured boundary phases")


def _nearest_intercurve_template(length_m: float, rng: random.Random) -> Mapping[str, Any]:
    rows = [row for row in STRAIGHT_TEMPLATES if row["role"] == "intercurve"]
    ranked = sorted(
        rows,
        key=lambda row: abs(math.log(max(length_m, 1.0) / float(row["length_m"]))),
    )
    return ranked[rng.randrange(min(3, len(ranked)))]


def _straight_template(
    segment_index: int,
    segment_count: int,
    length_m: float,
    rng: random.Random,
) -> Mapping[str, Any]:
    if segment_index == 0:
        return next(row for row in STRAIGHT_TEMPLATES if row["role"] == "start_endpoint")
    if segment_index == segment_count - 1:
        return next(row for row in STRAIGHT_TEMPLATES if row["role"] == "end_endpoint")
    return _nearest_intercurve_template(length_m, rng)


def _short_chain_from_left(
    start: float,
    count: int,
    limit: float,
    rng: random.Random,
) -> list[float]:
    values: list[float] = []
    position = start
    for _ in range(count):
        candidate = position + _draw(SHORT_GAPS_M, rng)
        if candidate >= limit - 1.0:
            break
        values.append(candidate)
        position = candidate
    return values


def _short_chain_from_right(
    end: float,
    count: int,
    limit: float,
    rng: random.Random,
) -> list[float]:
    values: list[float] = []
    position = end
    for _ in range(count):
        candidate = position - _draw(SHORT_GAPS_M, rng)
        if candidate <= limit + 1.0:
            break
        values.append(candidate)
        position = candidate
    return sorted(values)


def _segment_points(
    *,
    segment_index: int,
    segment_count: int,
    segment_start: float,
    segment_end: float,
    left_anchor: float,
    right_anchor: float,
    is_straight: bool,
    rng: random.Random,
) -> list[float]:
    if not is_straight:
        return [
            left_anchor,
            *_fill_interval(
                left_anchor, right_anchor,
                pool=SHORT_GAPS_M, target_m=20.0, rng=rng,
            ),
            right_anchor,
        ]

    length_m = segment_end - segment_start
    template = _straight_template(segment_index, segment_count, length_m, rng)
    left_count = 0 if segment_index == 0 else max(
        1, int(template["left_short_gap_count"])
    )
    right_count = 0 if segment_index == segment_count - 1 else max(
        1, int(template["right_short_gap_count"])
    )

    # Endpoint roles retain only their boundary-facing short run.  A long
    # synthetic endpoint straight is not made all-short merely because the
    # measured Chenghua start straight is short.
    all_short = bool(template["all_short"]) and length_m <= max(
        220.0, 1.35 * float(template["length_m"])
    )
    if all_short:
        return [
            left_anchor,
            *_fill_interval(
                left_anchor, right_anchor,
                pool=SHORT_GAPS_M, target_m=20.0, rng=rng,
            ),
            right_anchor,
        ]

    left_chain = _short_chain_from_left(
        left_anchor, left_count, right_anchor, rng
    )
    left_edge = left_chain[-1] if left_chain else left_anchor
    right_chain = _short_chain_from_right(
        right_anchor, right_count, left_edge, rng
    )
    right_edge = right_chain[0] if right_chain else right_anchor
    if right_edge - left_edge < 25.0:
        return [
            left_anchor,
            *_fill_interval(
                left_anchor, right_anchor,
                pool=SHORT_GAPS_M, target_m=20.0, rng=rng,
            ),
            right_anchor,
        ]
    return [
        left_anchor,
        *left_chain,
        *_fill_interval(
            left_edge, right_edge,
            pool=LONG_GAPS_M, target_m=50.0, rng=rng,
        ),
        *right_chain,
        right_anchor,
    ]


def _global_sample_mileages(
    geometry: RouteGeometry,
    seed: int,
    *,
    line_interval_m: float = 50.0,
    curve_interval_m: float = 20.0,
) -> torch.Tensor:
    if not math.isclose(line_interval_m, 50.0) or not math.isclose(curve_interval_m, 20.0):
        raise ValueError("the measured Chenghua template is calibrated for 50/20 m")
    lengths = geometry.lengths.double().contiguous()
    breaks = lengths.cumsum(0)
    boundaries = breaks[:-1]
    starts = torch.cat((torch.zeros(1, dtype=torch.float64), boundaries))
    total = float(breaks[-1])
    rng = random.Random(_stable_int(seed, GLOBAL_SURVEY_POLICY, TEMPLATE_SHA256))
    left, right, _source_indices = _choose_boundary_anchors(boundaries, lengths, rng)

    values: list[float] = []
    segment_count = int(lengths.numel())
    for index in range(segment_count):
        start = float(starts[index])
        end = float(breaks[index])
        left_anchor = 0.0 if index == 0 else right[index - 1]
        right_anchor = total if index == segment_count - 1 else left[index]
        points = _segment_points(
            segment_index=index,
            segment_count=segment_count,
            segment_start=start,
            segment_end=end,
            left_anchor=left_anchor,
            right_anchor=right_anchor,
            is_straight=int(geometry.segment_pattern[index]) == 0,
            rng=rng,
        )
        values.extend(points)

    stations = torch.tensor(sorted(set(values)), dtype=torch.float64)
    if stations.numel() < 2 or not bool(torch.all(stations[1:] > stations[:-1])):
        raise RuntimeError("measured-phase stations are not strictly increasing")
    if float(stations[0]) != 0.0 or not math.isclose(float(stations[-1]), total, abs_tol=1e-8):
        raise RuntimeError("measured-phase stations lost route endpoints")
    if boundaries.numel() and bool(torch.any(
        torch.min(torch.abs(stations[:, None] - boundaries[None, :]), dim=0).values
        < 1.0e-7
    )):
        raise RuntimeError("internal design boundary leaked into observations")
    support = raw_segment_support(geometry, stations)
    if int(support["interior_counts"].min()) < 2:
        raise RuntimeError("measured-phase schedule lacks two strict interior points per segment")

    for index, boundary in enumerate(boundaries.tolist()):
        insertion = int(torch.searchsorted(
            stations, torch.tensor(boundary, dtype=torch.float64), right=False
        ))
        bracket = float(stations[insertion] - stations[insertion - 1])
        if not 15.0 < bracket < 25.0:
            raise RuntimeError(f"boundary {index} lost its measured short bracket")
        if index % 4 in (0, 3):
            previous_gap = float(stations[insertion - 1] - stations[insertion - 2])
            next_gap = float(stations[insertion + 1] - stations[insertion])
            if previous_gap >= 35.0 or next_gap >= 35.0:
                raise RuntimeError(f"outer boundary {index} regained a 50/20 cadence switch")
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
        raise ValueError("measured-phase training forbids observation stress")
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
        raise ValueError("spec does not declare the v13 measured-phase survey policy")
    sample = _v7.generate_route(spec, **kwargs)
    sample["global_survey_policy"] = GLOBAL_SURVEY_POLICY
    sample["interior_support_policy"] = INTERIOR_SUPPORT_POLICY
    sample["sampling_template_sha256"] = TEMPLATE_SHA256
    sample["observation_flow"] = OBSERVATION_FLOW
    return sample


def batch_from_specs(
    specs: list[Mapping[str, Any]],
    *,
    output_points: int,
    device: torch.device | str = "cpu",
    **kwargs: Any,
) -> dict[str, Any]:
    samples = [generate_route(spec, output_points=output_points, **kwargs) for spec in specs]
    keys = (
        "points", "labels", "fractions", "boundary_fraction", "total_m",
        "lengths", "radii", "signs",
    )
    return {
        key: torch.stack([sample[key] for sample in samples]).to(device)
        for key in keys
    }
