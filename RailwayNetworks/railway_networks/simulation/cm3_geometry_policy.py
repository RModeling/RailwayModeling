"""Versioned synthetic straight-length bounds, separate from observation noise."""
from __future__ import annotations

import hashlib
import math
from pathlib import Path
from typing import Any, Mapping

LEGACY_GEOMETRY = "legacy_geometry_v5"
RESOLVABLE_GEOMETRY = "resolvable_straights_v1"
GEOMETRY_POLICIES = (LEGACY_GEOMETRY, RESOLVABLE_GEOMETRY)
MINIMUM_STRAIGHT_M = 60.0
SHORT_PROFILE_RANGE_M = (60.0, 180.0)
SHORT_PATTERN_RANGE_M = (60.0, 240.0)
REFERENCE_GRID_M = 10.0
MINIMUM_GRID_INTERVALS = 6


def resolve_geometry_policy(spec: Mapping[str, Any]) -> str:
    policy = str(spec.get("geometry_policy", LEGACY_GEOMETRY))
    if policy not in GEOMETRY_POLICIES:
        raise ValueError(f"unknown CM3 geometry policy: {policy}")
    return policy


def geometry_contract(policy: str) -> dict[str, Any]:
    policy = resolve_geometry_policy({"geometry_policy": policy})
    result: dict[str, Any] = {"id": policy}
    if policy == RESOLVABLE_GEOMETRY:
        result.update(
            minimum_straight_m=MINIMUM_STRAIGHT_M,
            short_profile_range_m=list(SHORT_PROFILE_RANGE_M),
            large_radius_short_pattern_range_m=list(SHORT_PATTERN_RANGE_M),
            ordinary_straight_range_m=[120.0, 1800.0],
            ordinary_front_straight_range_m=[320.0, 3200.0],
            ordinary_rear_straight_range_m=[240.0, 2600.0],
            reference_grid_interval_m=REFERENCE_GRID_M,
            minimum_grid_intervals=MINIMUM_GRID_INTERVALS,
            bound_basis="fixed_synthetic_resolution_envelope_6_intervals_on_10m_grid",
            railway_normative_minimum_claim=False,
            model_success_guaranteed=False,
            measured_numeric_statistics_used_as_generation_parameters=False,
            straight_draw_order_preserved=True,
            radii_spirals_circles_signs_and_allocation_unchanged=True,
            minimum_raw_measurement_points_per_segment=2,
            raw_point_count_includes_measured_segment_endpoints=True,
            shared_measured_endpoints_stored_once=True,
            nominal_raw_line_interval_m=50.0,
            nominal_raw_curve_interval_m=20.0,
            observation_flow="noisy_raw_measurements_then_interpolation_to_model_grid",
            analytic_fit_input="saved_raw_measurements_not_interpolated_grid",
        )
    return result


def geometry_policy_sha256() -> str:
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def verify_geometry_audit(manifest: Mapping[str, Any], audit: Mapping[str, Any]) -> None:
    policy = resolve_geometry_policy(manifest)
    if policy == RESOLVABLE_GEOMETRY:
        if (manifest.get("geometry_contract") != geometry_contract(policy)
                or audit.get("geometry_policy") != policy
                or audit.get("geometry_policy_sha256") != geometry_policy_sha256()):
            raise RuntimeError("straight-length policy differs from its audited contract")


def verify_geometry_grid(spec: Mapping[str, Any], grid_interval_m: float) -> None:
    if resolve_geometry_policy(spec) == RESOLVABLE_GEOMETRY:
        grid = float(grid_interval_m)
        if (not math.isfinite(grid) or grid <= 0
                or MINIMUM_STRAIGHT_M / grid < MINIMUM_GRID_INTERVALS):
            raise ValueError("straight-length policy requires at least 6 grid intervals per minimum straight")
