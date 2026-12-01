"""Explicit observation policies; old specs retain their original v5 noise."""
from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any, Mapping

LEGACY_POLICY = "legacy_profile_v5"
HIGH_PRECISION_POLICY = "high_precision_v1"
NOISE_ONLY_POLICY = "v9_marginal_noise_no_missing_v1"
POLICIES = (LEGACY_POLICY, HIGH_PRECISION_POLICY, NOISE_ONLY_POLICY)
REGULAR_SIGMA_RANGE_M = (0.0005, 0.006)
NOISE_ONLY_TIER_RANGES_M = {
    "low": REGULAR_SIGMA_RANGE_M,
    "medium": (0.002, 0.012),
    "high": (0.012, 0.030),
    "very_high": (0.015, 0.035),
}
NOISE_ONLY_TIER_WEIGHTS_PER_1000 = {
    "low": 676,
    "medium": 134,
    "high": 134,
    "very_high": 56,
}


def resolve_observation_policy(spec: Mapping[str, Any]) -> str:
    policy = str(spec.get("observation_policy", LEGACY_POLICY))
    if policy not in POLICIES:
        raise ValueError(f"unknown CM3 observation policy: {policy}")
    return policy


def noise_only_sigma_range_m(spec: Mapping[str, Any]) -> tuple[float, float]:
    tier = str(spec.get("noise_only_tier", ""))
    try:
        return NOISE_ONLY_TIER_RANGES_M[tier]
    except KeyError as error:
        raise ValueError(f"unknown noise-only tier: {tier!r}") from error


def observation_contract(policy: str) -> dict[str, Any]:
    policy = resolve_observation_policy({"observation_policy": policy})
    contract: dict[str, Any] = {"id": policy}
    if policy == HIGH_PRECISION_POLICY:
        contract.update(
            noise_sigma_range_m=list(REGULAR_SIGMA_RANGE_M),
            noise_sigma_is_not_a_maximum_error=True,
            artificial_missing_blocks=False,
            artificial_irregular_sampling=False,
            noise_prior_source="unchanged_existing_regular_v5_engineering_prior",
            measured_residuals_used_to_calibrate_noise=False,
            difficulty_profile_semantics="legacy_geometry_and_allocation_stratum_not_observation_stress",
            test_view_semantics="original_view_allocation_retained_no_noise_missing_sparse_OOD_claim",
            geometry_and_route_allocation_unchanged=True,
        )
    elif policy == NOISE_ONLY_POLICY:
        contract.update(
            tier_weights_per_1000=dict(NOISE_ONLY_TIER_WEIGHTS_PER_1000),
            tier_noise_sigma_range_m={
                tier: list(bounds)
                for tier, bounds in NOISE_ONLY_TIER_RANGES_M.items()
            },
            noise_sigma_is_not_a_maximum_error=True,
            noise_direction="independent_gaussian_lateral_at_raw_measurements",
            artificial_missing_blocks=False,
            artificial_irregular_sampling=False,
            correlated_residuals=False,
            noise_prior_source="legacy_v9_training_marginal_profile_mixture",
            geometry_and_route_allocation_unchanged=True,
        )
    else:
        contract["difficulty_profile_semantics"] = "original_v5_geometry_and_observation_stress"
    return contract


def policy_source_sha256() -> str:
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def verify_observation_audit(manifest: Mapping[str, Any], audit: Mapping[str, Any]) -> None:
    policy = resolve_observation_policy(manifest)
    if policy in {HIGH_PRECISION_POLICY, NOISE_ONLY_POLICY}:
        if (audit.get("observation_policy") != policy
                or audit.get("observation_policy_sha256") != policy_source_sha256()
                or manifest.get("observation_contract") != observation_contract(policy)):
            raise RuntimeError("observation policy differs from its audited contract")
