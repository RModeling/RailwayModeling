"""Versioned joint-geometry runtime built on the audited v5 observation path.

The v5 observation implementation remains the single source of truth for raw
50/20 m measurements and 10 m interpolation.  This module adds immutable,
hash-bound explicit design geometry while preserving the v5 schema consumed by
the established stage-1 and stage-2 pipelines.
"""

from __future__ import annotations

import hashlib
import json
import math
import threading
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Mapping, Sequence

import torch

from . import cm3_route_specs_runtime_v5 as _v5
from .cm3_geometry_policy import MINIMUM_STRAIGHT_M, RESOLVABLE_GEOMETRY, resolve_geometry_policy


RUNTIME_VERSION = _v5.RUNTIME_VERSION
BASE_RUNTIME_SHA256 = hashlib.sha256(Path(_v5.__file__).read_bytes()).hexdigest()
JOINT_GEOMETRY_POLICY = "joint_measured_envelope_v1"
JOINT_GEOMETRY_FAMILIES = (
    "small_radius_dense",
    "chenghua_mixed_curves",
    "alignment91_long_sparse",
)
GEOMETRY_KEYS = _v5.GEOMETRY_KEYS
SAMPLE_KEYS = _v5.SAMPLE_KEYS
RouteGeometry = _v5.RouteGeometry
ENGINEERING_RADII_M = _v5.ENGINEERING_RADII_M
MAX_DESIGN_RADIUS_M = _v5.MAX_DESIGN_RADIUS_M
RADIUS_SAMPLING_POLICIES = _v5.RADIUS_SAMPLING_POLICIES

_OVERRIDE_LOCK = threading.RLock()


def _canonical_explicit_geometry(payload: Mapping[str, Any]) -> bytes:
    return json.dumps(
        payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True
    ).encode("ascii")


def explicit_geometry_sha256(payload: Mapping[str, Any]) -> str:
    return hashlib.sha256(_canonical_explicit_geometry(payload)).hexdigest()


def geometry_from_spec(spec: Mapping[str, Any]) -> RouteGeometry:
    explicit = spec.get("explicit_geometry")
    if explicit is None:
        return _v5.geometry_from_spec(spec)
    if spec.get("joint_geometry_policy") != JOINT_GEOMETRY_POLICY:
        raise ValueError("explicit geometry requires the versioned joint geometry policy")
    family = str(spec.get("joint_geometry_family", ""))
    if family not in JOINT_GEOMETRY_FAMILIES:
        raise ValueError(f"unknown joint geometry family: {family}")
    if int(explicit.get("geometry_seed", -1)) != int(spec["geometry_seed"]):
        raise RuntimeError("explicit geometry is not bound to this geometry_seed")
    expected_hash = str(spec.get("explicit_geometry_sha256", ""))
    if not expected_hash or explicit_geometry_sha256(explicit) != expected_hash:
        raise RuntimeError("explicit geometry hash mismatch")

    lengths = torch.tensor(explicit["lengths_m"], dtype=torch.float32)
    radii = torch.tensor(explicit["radii_m"], dtype=torch.float32)
    signs = torch.tensor(explicit["signs"], dtype=torch.float32)
    unit_count = int(spec["unit_count"])
    if lengths.numel() != 4 * unit_count + 1:
        raise ValueError("explicit geometry has the wrong segment count")
    if radii.numel() != unit_count or signs.numel() != unit_count:
        raise ValueError("explicit geometry has the wrong unit count")
    if not all(torch.isfinite(value).all() for value in (lengths, radii, signs)):
        raise ValueError("explicit geometry contains a non-finite value")
    if bool((lengths <= 0).any()):
        raise ValueError("explicit geometry contains a non-positive segment")
    if resolve_geometry_policy(spec) == RESOLVABLE_GEOMETRY:
        if float(lengths[::4].min()) < MINIMUM_STRAIGHT_M:
            raise ValueError("explicit geometry contains a straight below 60 m")
    minimum_radius = float(spec["minimum_design_radius_m"])
    if float(radii.min()) + 1.0e-5 < minimum_radius:
        raise ValueError("explicit radius violates the design-speed minimum")
    if float(radii.max()) > MAX_DESIGN_RADIUS_M + 1.0e-5:
        raise ValueError("explicit radius exceeds the dataset cap")
    if not bool(torch.all(signs.abs() == 1.0)):
        raise ValueError("explicit turn signs must be +/-1")

    scenario = str(spec.get("operating_scenario", ""))
    if scenario.startswith("low_speed_special_"):
        mask = radii < 500.0
        if int(mask.sum()) != 1:
            raise ValueError("low-speed explicit geometry must contain one sub-500 m curve")
        small = float(radii[mask].item())
        if not minimum_radius <= small <= 1.05 * minimum_radius + 1.0e-5:
            raise ValueError("low-speed explicit radius is outside its declared buffer")

    segment_pattern = torch.tensor(
        ([0, 1, 2, 3] * unit_count) + [0], dtype=torch.long
    )
    total_m = float(lengths.sum().item())
    if not math.isfinite(total_m) or total_m <= 0.0:
        raise ValueError("invalid explicit route length")
    boundary_fraction = lengths.cumsum(0)[:-1] / total_m
    hard = _v5._hard_indices(
        unit_count,
        str(spec.get("hard_unit_placement", "distributed")),
        int(spec["geometry_seed"]),
    )
    return RouteGeometry(
        lengths=lengths,
        radii=radii,
        signs=signs,
        segment_pattern=segment_pattern,
        boundary_fraction=boundary_fraction,
        total_m=total_m,
        hard_unit_indices=tuple(hard),
    )


@contextmanager
def _explicit_geometry_override():
    """Route v5's observation code through this module's geometry decoder."""
    with _OVERRIDE_LOCK:
        original = _v5.geometry_from_spec
        _v5.geometry_from_spec = geometry_from_spec
        try:
            yield
        finally:
            _v5.geometry_from_spec = original


def generate_route(spec: Mapping[str, Any], **kwargs: Any) -> dict[str, Any]:
    with _explicit_geometry_override():
        sample = _v5.generate_route(spec, **kwargs)
    if spec.get("joint_geometry_policy"):
        sample["joint_geometry_policy"] = str(spec["joint_geometry_policy"])
        sample["joint_geometry_family"] = str(spec["joint_geometry_family"])
        sample["explicit_geometry_sha256"] = str(spec["explicit_geometry_sha256"])
    return sample


def batch_from_specs(
    specs: Sequence[Mapping[str, Any]], *, output_points: int,
    device: torch.device | str = "cpu", **kwargs: Any,
) -> dict[str, Any]:
    with _explicit_geometry_override():
        return _v5.batch_from_specs(
            specs, output_points=output_points, device=device, **kwargs
        )


# Private helpers are intentionally forwarded because the established audited
# stage-1/stage-2 code uses them as part of its frozen data contract.
_window_starts = _v5._window_starts
_observation_settings = _v5._observation_settings
_points_from_mileages = _v5._points_from_mileages
_sampling_fractions = _v5._sampling_fractions
_raw_sample_mileages = _v5._raw_sample_mileages
_interpolate_polyline = _v5._interpolate_polyline
raw_segment_support = _v5.raw_segment_support
tensor_hash = _v5.tensor_hash
geometry_hash = _v5.geometry_hash
read_specs = _v5.read_specs


def __getattr__(name: str) -> Any:
    return getattr(_v5, name)
