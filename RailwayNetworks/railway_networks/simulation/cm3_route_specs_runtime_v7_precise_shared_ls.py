"""Precise shared-Ls observation runtime for the corrected CM3 pilot.

This module deliberately leaves the v5/v6 runtimes untouched.  It accepts the
same explicit joint-geometry specs only after they have been version-marked and
made exactly symmetric (Ls1 == Ls2).  Raw observations remain segment-aware
50/20 m measurements.  The 0.25 m spacing below is an internal coordinate
integration step, never an observation or network sampling interval.
"""

from __future__ import annotations

import hashlib
import math
import random
from pathlib import Path
from typing import Any, Mapping, Sequence

import torch

from . import cm3_route_specs_runtime_v5 as _v5
from . import cm3_route_specs_runtime_v6_joint as _v6
from .cm3_geometry_policy import RESOLVABLE_GEOMETRY, resolve_geometry_policy


RUNTIME_VERSION = _v5.RUNTIME_VERSION
BASE_RUNTIME_SHA256 = hashlib.sha256(Path(_v6.__file__).read_bytes()).hexdigest()
PRECISE_COORDINATE_POLICY = "curve_midpoint_integration_0p25m_float64_v1"
SHARED_LS_POLICY = "exact_shared_ls_v1"
INTERNAL_CURVE_STEP_M = 0.25

RouteGeometry = _v5.RouteGeometry
GEOMETRY_KEYS = _v5.GEOMETRY_KEYS
SAMPLE_KEYS = _v5.SAMPLE_KEYS
ENGINEERING_RADII_M = _v5.ENGINEERING_RADII_M
MAX_DESIGN_RADIUS_M = _v5.MAX_DESIGN_RADIUS_M
RADIUS_SAMPLING_POLICIES = _v5.RADIUS_SAMPLING_POLICIES
JOINT_GEOMETRY_FAMILIES = _v6.JOINT_GEOMETRY_FAMILIES


def geometry_from_spec(spec: Mapping[str, Any]) -> RouteGeometry:
    """Decode validated explicit design geometry without float32 accumulation."""
    if spec.get("coordinate_generation_policy") != PRECISE_COORDINATE_POLICY:
        raise ValueError("precise runtime requires its coordinate-generation policy")
    if spec.get("shared_ls_policy") != SHARED_LS_POLICY:
        raise ValueError("precise runtime requires the exact shared-Ls policy")
    explicit = spec.get("explicit_geometry")
    if explicit is None:
        raise ValueError("precise runtime requires hash-bound explicit geometry")

    # Retain all established v6 engineering/scenario/hash checks first.
    checked = _v6.geometry_from_spec(spec)
    lengths = torch.tensor(explicit["lengths_m"], dtype=torch.float64)
    radii = torch.tensor(explicit["radii_m"], dtype=torch.float64)
    signs = torch.tensor(explicit["signs"], dtype=torch.float64)
    unit_count = int(spec["unit_count"])
    if lengths.numel() != 4 * unit_count + 1:
        raise ValueError("explicit geometry has the wrong segment count")
    for index in range(unit_count):
        if float(lengths[4 * index + 1]) != float(lengths[4 * index + 3]):
            raise ValueError(f"unit {index + 1} violates exact Ls1=Ls2")
    total_m = float(lengths.sum(dtype=torch.float64))
    boundaries = lengths.cumsum(0)
    return RouteGeometry(
        lengths=lengths.contiguous(),
        radii=radii.contiguous(),
        signs=signs.contiguous(),
        segment_pattern=checked.segment_pattern.clone(),
        boundary_fraction=(boundaries[:-1] / total_m).contiguous(),
        total_m=total_m,
        hard_unit_indices=checked.hard_unit_indices,
    )


def _labels_and_curvature(
    mileages: torch.Tensor, geometry: RouteGeometry
) -> tuple[torch.Tensor, torch.Tensor]:
    query = mileages.to(dtype=torch.float64).contiguous()
    lengths = geometry.lengths.double()
    breaks = lengths.cumsum(0).contiguous()
    starts = torch.cat((torch.zeros(1, dtype=torch.float64), breaks[:-1]))
    index = torch.searchsorted(breaks, query, right=False).clamp(0, len(breaks) - 1)
    labels = geometry.segment_pattern[index]
    local = query - starts[index]
    segment_length = lengths[index].clamp_min(1.0e-12)
    unit_index = (index // 4).clamp(0, len(geometry.radii) - 1)
    inverse_radius = geometry.signs.double()[unit_index] / geometry.radii.double()[unit_index].clamp_min(1.0e-12)
    curvature = torch.zeros_like(query)
    curvature = torch.where(labels == 1, inverse_radius * (local / segment_length).clamp(0.0, 1.0), curvature)
    curvature = torch.where(labels == 2, inverse_radius, curvature)
    curvature = torch.where(labels == 3, inverse_radius * (1.0 - local / segment_length).clamp(0.0, 1.0), curvature)
    return labels.long(), curvature


def _integration_grid(
    query_m: torch.Tensor, geometry: RouteGeometry, step_m: float
) -> torch.Tensor:
    """Insert exact boundaries and fine curve-only integration nodes."""
    if step_m <= 0.0:
        raise ValueError("internal integration step must be positive")
    query = query_m.double().contiguous()
    if query.numel() < 2 or float(query[0]) != 0.0:
        raise ValueError("coordinate integration query must start at route station zero")
    if not bool(torch.all(query[1:] > query[:-1])):
        raise ValueError("coordinate integration query must be strictly increasing")
    if abs(float(query[-1]) - geometry.total_m) > 1.0e-8:
        raise ValueError("coordinate integration query must end at the route extent")

    breaks = geometry.lengths.double().cumsum(0)
    starts = torch.cat((torch.zeros(1, dtype=torch.float64), breaks[:-1]))
    chunks: list[torch.Tensor] = []
    for index, (left_t, right_t) in enumerate(zip(starts, breaks)):
        left, right = float(left_t), float(right_t)
        requested = query[(query >= left_t) & (query <= right_t)]
        endpoints = torch.tensor([left, right], dtype=torch.float64)
        if int(geometry.segment_pattern[index]) == 0:
            nodes = torch.cat((requested, endpoints))
        else:
            count = max(1, int(math.ceil((right - left) / step_m)))
            fine = torch.linspace(left, right, count + 1, dtype=torch.float64)
            nodes = torch.cat((requested, endpoints, fine))
        nodes = nodes.sort().values.unique_consecutive()
        if chunks:
            nodes = nodes[1:]
        chunks.append(nodes)
    grid = torch.cat(chunks).contiguous()
    indices = torch.searchsorted(grid, query)
    if not torch.equal(grid[indices], query):
        raise RuntimeError("internal integration grid lost an observation station")
    return grid


def _points_from_mileages(
    mileages: torch.Tensor,
    geometry: RouteGeometry,
    start: torch.Tensor,
    theta0: float,
    *,
    internal_curve_step_m: float = INTERNAL_CURVE_STEP_M,
) -> torch.Tensor:
    query = mileages.double().contiguous()
    grid = _integration_grid(query, geometry, float(internal_curve_step_m))
    midpoint = 0.5 * (grid[1:] + grid[:-1])
    _, curvature = _labels_and_curvature(midpoint, geometry)
    ds = grid[1:] - grid[:-1]
    dtheta = curvature * ds
    prefix = torch.cat((torch.zeros(1, dtype=torch.float64), dtheta.cumsum(0)[:-1]))
    theta_mid = float(theta0) + prefix + 0.5 * dtheta
    increments = ds[:, None] * torch.stack((theta_mid.cos(), theta_mid.sin()), dim=1)
    origin = start.double().reshape(2)
    points = torch.cat((origin[None], origin[None] + increments.cumsum(0)), dim=0)
    return points[torch.searchsorted(grid, query)].contiguous()


def _raw_sample_mileages(
    geometry: RouteGeometry, *, line_interval_m: float, curve_interval_m: float
) -> torch.Tensor:
    """Segment endpoints are shared; every closed segment has at least 2 points."""
    if line_interval_m <= 0.0 or curve_interval_m <= 0.0:
        raise ValueError("raw sampling intervals must be positive")
    breaks = geometry.lengths.double().cumsum(0)
    starts = torch.cat((torch.zeros(1, dtype=torch.float64), breaks[:-1]))
    chunks: list[torch.Tensor] = []
    for index, length_t in enumerate(geometry.lengths.double()):
        length = float(length_t)
        interval = line_interval_m if int(geometry.segment_pattern[index]) == 0 else curve_interval_m
        count = max(1, int(math.ceil(length / interval)))
        chunk = torch.linspace(float(starts[index]), float(breaks[index]), count + 1, dtype=torch.float64)
        if chunks:
            chunk = chunk[1:]
        chunks.append(chunk)
    result = torch.cat(chunks).contiguous()
    if not bool(torch.all(result[1:] > result[:-1])):
        raise RuntimeError("raw measurement stations are not strictly increasing")
    return result


def _interpolate_polyline(
    source_m: torch.Tensor, source_points: torch.Tensor, target_m: torch.Tensor
) -> torch.Tensor:
    source = source_m.double().contiguous()
    target = target_m.double().contiguous()
    points = source_points.double().contiguous()
    right = torch.searchsorted(source, target, right=False).clamp(1, source.numel() - 1)
    left = right - 1
    span = (source[right] - source[left]).clamp_min(1.0e-12)
    weight = ((target - source[left]) / span).unsqueeze(1)
    return points[left] + weight * (points[right] - points[left])


def raw_segment_support(geometry: RouteGeometry, station_m: torch.Tensor) -> dict[str, Any]:
    breaks = geometry.lengths.double().cumsum(0)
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
    raw_m = _raw_sample_mileages(
        geometry, line_interval_m=line_interval_m, curve_interval_m=curve_interval_m)
    geometry_rng = random.Random(int(spec["geometry_seed"]) ^ 0x5EED5EED)
    start = torch.tensor([geometry_rng.uniform(-1000.0, 1000.0),
                          geometry_rng.uniform(-1000.0, 1000.0)], dtype=torch.float64)
    theta0 = geometry_rng.uniform(-math.pi, math.pi)
    clean = _points_from_mileages(raw_m, geometry, start, theta0)
    tangent = torch.empty_like(clean)
    tangent[1:-1] = clean[2:] - clean[:-2]
    tangent[0] = clean[1] - clean[0]
    tangent[-1] = clean[-1] - clean[-2]
    tangent = tangent / tangent.norm(dim=1, keepdim=True).clamp_min(1.0e-12)
    normal = torch.stack((-tangent[:, 1], tangent[:, 0]), dim=1)
    generator = torch.Generator(device="cpu").manual_seed(int(spec["observation_seed"]))
    # Draw in float32 to preserve the established seeded noise realization,
    # then apply it to the high-precision coordinates in float64.
    noise = torch.randn(raw_m.numel(), generator=generator, dtype=torch.float32)
    noise = noise * float(settings["noise_sigma_m"])
    observed = (clean + normal * noise.double()[:, None]).contiguous()
    missing = torch.zeros_like(raw_m, dtype=torch.bool)
    if bool(settings["missing"]):
        raise ValueError("precise high-accuracy pilot forbids artificial missing blocks")
    support = raw_segment_support(geometry, raw_m)
    if support["insufficient_segments"]:
        raise RuntimeError("a segment has fewer than two original measured points")
    labels, _ = _labels_and_curvature(raw_m, geometry)
    return dict(anchor_station_m=raw_m, anchor_points_clean=clean,
                anchor_points_observed=observed, anchor_normal_noise_m=noise,
                anchor_missing_mask=missing, raw_station_m=raw_m,
                raw_points=observed, raw_labels=labels,
                raw_segment_point_counts=support["counts"],
                raw_segment_interior_point_counts=support["interior_counts"])


def _windowed_route(
    spec: Mapping[str, Any], geometry: RouteGeometry, settings: Mapping[str, Any],
    *, grid_interval_m: float, line_sampling_interval_m: float,
    curve_sampling_interval_m: float, window_length_m: float,
    window_overlap_ratio: float, window_index: int,
) -> dict[str, Any]:
    if resolve_geometry_policy(spec) != RESOLVABLE_GEOMETRY:
        raise ValueError("precise pilot requires the resolvable-geometry policy")
    ratio = window_length_m / grid_interval_m
    if abs(ratio - round(ratio)) > 1.0e-8:
        raise ValueError("window length must be an integer multiple of grid interval")
    count = int(round(ratio)) + 1
    measured = _noisy_raw_measurements(
        spec, geometry, settings, line_interval_m=line_sampling_interval_m,
        curve_interval_m=curve_sampling_interval_m)
    raw_m = measured["raw_station_m"]
    clean_raw = measured["anchor_points_clean"]
    observed_raw = measured["raw_points"]
    starts = _v5._window_starts(geometry.total_m, window_length_m, window_overlap_ratio)
    if not 0 <= int(window_index) < len(starts):
        raise ValueError("window index outside route coverage")
    window_start = float(starts[int(window_index)])
    local_grid = torch.arange(count, dtype=torch.float64) * float(grid_interval_m)
    absolute_grid = local_grid + window_start
    inside = absolute_grid <= geometry.total_m
    query = absolute_grid[inside]
    clean = torch.empty((count, 2), dtype=torch.float64)
    observed = torch.empty((count, 2), dtype=torch.float64)
    clean[inside] = _interpolate_polyline(raw_m, clean_raw, query)
    observed[inside] = _interpolate_polyline(raw_m, observed_raw, query)
    if bool((~inside).any()):
        tangent = clean_raw[-1] - clean_raw[-2]
        tangent = tangent / tangent.norm().clamp_min(1.0e-12)
        distance = (absolute_grid[~inside] - geometry.total_m)[:, None]
        clean[~inside] = clean_raw[-1] + distance * tangent
        observed[~inside] = observed_raw[-1] + distance * tangent
    labels, _ = _labels_and_curvature(absolute_grid.clamp_max(geometry.total_m), geometry)
    labels = labels.masked_fill(~inside, 0)
    points = observed.float().contiguous()
    clean_model = clean.float().contiguous()
    tangent = torch.empty_like(clean_model)
    tangent[1:-1] = clean_model[2:] - clean_model[:-2]
    tangent[0] = clean_model[1] - clean_model[0]
    tangent[-1] = clean_model[-1] - clean_model[-2]
    tangent = tangent / tangent.norm(dim=1, keepdim=True).clamp_min(1.0e-8)
    normal = torch.stack((-tangent[:, 1], tangent[:, 0]), dim=1)
    boundaries = geometry.lengths.double().cumsum(0)[:-1]
    result: dict[str, Any] = {
        "points": points,
        "labels": labels.contiguous(),
        "fractions": (local_grid / window_length_m).float().contiguous(),
        "boundary_fraction": ((boundaries - window_start) / window_length_m).contiguous(),
        "total_m": torch.tensor(window_length_m, dtype=torch.float64),
        "window_start_m": window_start,
        "window_count": len(starts),
        "station_m": absolute_grid.contiguous(),
        "inside_route_mask": inside.contiguous(),
        "normal_noise_m": ((points - clean_model) * normal).sum(1).contiguous(),
        "interpolated_noise_xy_m": (points - clean_model).contiguous(),
        "observation_flow": "noisy_50m_20m_raw_measurements_then_interpolation_to_10m_grid",
        "internal_coordinate_integration_step_m": INTERNAL_CURVE_STEP_M,
    }
    result.update(measured)
    return result


def generate_route(
    spec: Mapping[str, Any], *, output_points: int | None = None,
    grid_interval_m: float | None = None, line_sampling_interval_m: float = 50.0,
    curve_sampling_interval_m: float = 20.0, window_length_m: float | None = None,
    window_overlap_ratio: float = 0.20,
) -> dict[str, Any]:
    if spec.get("fixed_sample_path"):
        from .cm3_fixed_sample_store import load_fixed_sample
        return load_fixed_sample(
            spec, output_points=output_points, grid_interval_m=grid_interval_m,
            line_sampling_interval_m=line_sampling_interval_m,
            curve_sampling_interval_m=curve_sampling_interval_m,
            window_length_m=window_length_m,
            window_overlap_ratio=window_overlap_ratio)
    geometry = geometry_from_spec(spec)
    observation_seed = int(spec["observation_seed"])
    settings = _v5._observation_settings(spec, random.Random(observation_seed))
    if bool(settings["irregular"]) or bool(settings["missing"]):
        raise ValueError("precise pilot permits regular high-precision observations only")
    if window_length_m is None or grid_interval_m is None:
        raise ValueError("precise runtime generation requires fixed-grid window mode")
    expected = int(round(float(window_length_m) / float(grid_interval_m))) + 1
    if output_points is not None and int(output_points) != expected:
        raise ValueError("output_points does not match the fixed-grid window")
    window = _windowed_route(
        spec, geometry, settings, grid_interval_m=float(grid_interval_m),
        line_sampling_interval_m=float(line_sampling_interval_m),
        curve_sampling_interval_m=float(curve_sampling_interval_m),
        window_length_m=float(window_length_m),
        window_overlap_ratio=float(window_overlap_ratio),
        window_index=int(spec.get("_window_index", 0)))
    result = {
        "runtime_version": RUNTIME_VERSION,
        "route_id": str(spec["route_id"]),
        "base_alignment_id": str(spec["base_alignment_id"]),
        "difficulty_profile": str(spec["difficulty_profile"]),
        "composition_pattern": str(spec["composition_pattern"]),
        "operating_scenario": str(spec["operating_scenario"]),
        "lengths": geometry.lengths,
        "radii": geometry.radii,
        "signs": geometry.signs,
        "segment_pattern": geometry.segment_pattern,
        "hard_unit_indices": geometry.hard_unit_indices,
        "boundary_types": torch.arange(4 * int(spec["unit_count"]), dtype=torch.long) % 4,
        "noise_sigma_m": float(settings["noise_sigma_m"]),
        "observation_irregular": False,
        "observation_missing": False,
        "geometry_policy": resolve_geometry_policy(spec),
        "observation_policy": _v5.resolve_observation_policy(spec),
        "coordinate_generation_policy": PRECISE_COORDINATE_POLICY,
        "shared_ls_policy": SHARED_LS_POLICY,
    }
    result.update(window)
    return result


def batch_from_specs(
    specs: Sequence[Mapping[str, Any]], *, output_points: int,
    device: torch.device | str = "cpu", **kwargs: Any,
) -> dict[str, Any]:
    samples = [generate_route(spec, output_points=output_points, **kwargs) for spec in specs]
    keys = ("points", "labels", "fractions", "boundary_fraction", "total_m",
            "lengths", "radii", "signs")
    return {key: torch.stack([sample[key] for sample in samples]).to(device) for key in keys}


_window_starts = _v5._window_starts
_observation_settings = _v5._observation_settings
_sampling_fractions = _v5._sampling_fractions
tensor_hash = _v5.tensor_hash
geometry_hash = _v5.geometry_hash
read_specs = _v5.read_specs
