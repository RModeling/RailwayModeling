"""Generate synthetic route observations and corresponding design geometry."""

from __future__ import annotations

import argparse
from contextlib import contextmanager
import gzip
import hashlib
import json
from pathlib import Path
import re
import threading

import torch

from . import cm3_route_specs_runtime_v13_chenghua_sampling_leakfree as runtime
from . import cm3_route_specs_runtime_v5 as legacy_geometry
from . import difficult_geometry, materialize_cm3_fixed_samples_v6_joint as materialize
from .calibrated_observations import POLICY, _RAW_CACHE, empirical_raw
from .cm3_fixed_sample_store import content_hash, spec_hash
from .cm3_route_specs_runtime_v6_joint import JOINT_GEOMETRY_POLICY, explicit_geometry_sha256


PROFILES = {
    "chenghua": (1.2544000000000002, 0.0174, 0.0075, 0.2, 2.5),
    "alignment91": (1.2744, 0.0166, 0.0012, 0.0, 2.0),
}
_GENERATION_LOCK = threading.RLock()


def make_spec(unit_count: int, seed: int, domain: str, profile: str, split: str) -> dict:
    """Create a fresh specification with independent geometry and observation seeds."""
    if not 1 <= unit_count <= 70 or seed < 0:
        raise ValueError("Use 1–70 units and a nonnegative seed.")
    scale, corr, local, probability, heavy = PROFILES[profile]
    route_id = f"synthetic_{seed}_{unit_count}_{domain}_{profile}"
    spec = {
        "schema_version": 5,
        "route_id": route_id,
        "base_alignment_id": f"synthetic_{seed}_{unit_count}_{domain}",
        "split": split,
        "unit_count": unit_count,
        "unit_band": f"{(unit_count - 1) // 10 * 10 + 1:02d}_{((unit_count - 1) // 10 + 1) * 10:02d}",
        "max_units": 70,
        "geometry_seed": seed,
        "observation_seed": seed ^ 0x053D215B,
        "difficulty_profile": "multi_factor_hard" if domain == "difficult" else "regular",
        "composition_pattern": "alternating_direction",
        "hard_unit_placement": "distributed",
        "operating_scenario": "conventional_mainline",
        "minimum_design_radius_m": 500.0,
        "design_speed_kmh": 80,
        "difficult_terrain": False,
        "small_radius_unit_count": 0,
        "geometry_policy": "resolvable_straights_v1",
        "joint_geometry_policy": JOINT_GEOMETRY_POLICY,
        "radius_sampling_policy": "legacy_uniform_v5",
        "coordinate_generation_policy": runtime.PRECISE_COORDINATE_POLICY,
        "shared_ls_policy": runtime.SHARED_LS_POLICY,
        "global_survey_policy": runtime.GLOBAL_SURVEY_POLICY,
        "interior_support_policy": runtime.INTERIOR_SUPPORT_POLICY,
        "observation_policy": POLICY,
        "empirical_disturbance_profile": profile,
        "empirical_disturbance_parameters": dict(
            correlated_sigma_m=corr,
            local_sigma_m=local,
            local_heavy_probability=probability,
            local_heavy_scale=heavy,
        ),
        "empirical_disturbance_scale": scale,
        "empirical_disturbance_seed": seed ^ 0x5DEECE66D,
    }
    if domain == "difficult":
        explicit, metrics = difficult_geometry._build_geometry({**spec, "low_speed_special": False})
        spec.update(
            metrics,
            minimum_design_radius_m=300.0,
            difficult_terrain=True,
            operating_scenario="p95_difficult_small_radius_dense",
        )
    elif domain == "broad":
        geometry = legacy_geometry.geometry_from_spec(spec)
        explicit = dict(
            format="cm3_explicit_joint_geometry_v1", geometry_seed=seed,
            family="chenghua_mixed_curves", source="legacy_uniform_v5",
            lengths_m=geometry.lengths.tolist(), radii_m=geometry.radii.tolist(),
            signs=geometry.signs.tolist(),
        )
    else:
        raise ValueError(f"Unsupported domain: {domain}")
    spec.update(
        joint_geometry_family=explicit["family"],
        explicit_geometry=explicit,
        explicit_geometry_sha256=explicit_geometry_sha256(explicit),
    )
    return spec


@contextmanager
def _calibrated_runtime():
    with _GENERATION_LOCK:
        saved = runtime._v7._noisy_raw_measurements
        _RAW_CACHE.clear()
        runtime._v7._noisy_raw_measurements = empirical_raw
        try:
            yield
        finally:
            runtime._v7._noisy_raw_measurements = saved
            _RAW_CACHE.clear()


def materialize_route(spec: dict) -> dict:
    """Generate a full route and its labeled stage-one windows in memory."""
    source = {key: value for key, value in spec.items() if not key.startswith(("fixed_sample", "_"))}
    if source["observation_policy"] != POLICY:
        raise ValueError(f"Expected the {POLICY} policy.")
    with _calibrated_runtime():
        payload = materialize.build_sample({**source, "observation_policy": "high_precision_v1"})
    payload.update(spec=source, spec_sha256=spec_hash(source))
    samples = [payload["sample"], *payload["windows"]]
    for sample in samples:
        sample.update(
            observation_policy=POLICY, observation_missing=False,
            observation_flow="clean_geometry_plus_scaled_c_disturbance_then_raw_interpolation",
        )
    payload["content_hashes"] = [content_hash(sample) for sample in samples]
    return payload


def _read_specs(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8-sig") as stream:
        yield from (json.loads(line) for line in stream if line.strip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--specs", type=Path, help="Route specifications in JSONL or JSONL.GZ.")
    parser.add_argument("--units", type=int, nargs="+", default=[5])
    parser.add_argument("--count", type=int, default=1, help="Fresh routes to generate for each unit count.")
    parser.add_argument("--seed", type=int, default=20261019)
    parser.add_argument("--split", choices=["train", "val", "test"], default="train")
    parser.add_argument("--domain", choices=["broad", "difficult"], default="broad")
    parser.add_argument("--profile", choices=PROFILES, default="chenghua")
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be positive")
    args.output.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(1)
    specs = (
        _read_specs(args.specs) if args.specs
        else (make_spec(n, args.seed + i, args.domain, args.profile, args.split)
              for n in args.units for i in range(args.count))
    )
    with (args.output / "specs.jsonl").open("x", encoding="utf-8", newline="\n") as index:
        for spec in specs:
            route_id, split = spec["route_id"], spec["split"]
            if not re.fullmatch(r"[A-Za-z0-9_-]+", route_id) or split not in {"train", "val", "test"}:
                raise ValueError("Invalid route ID or split.")
            file = args.output / "samples" / split / (route_id + ".pt")
            file.parent.mkdir(parents=True, exist_ok=True)
            payload = materialize_route(spec)
            with file.open("xb") as stream:
                torch.save(payload, stream)
            row = {**payload["spec"], "fixed_sample_path": file.relative_to(args.output).as_posix(),
                   "fixed_sample_sha256": hashlib.sha256(file.read_bytes()).hexdigest()}
            index.write(json.dumps(row, ensure_ascii=False) + "\n")
            print(route_id, len(payload["sample"]["raw_station_m"]), len(payload["windows"]), flush=True)


if __name__ == "__main__":
    main()
