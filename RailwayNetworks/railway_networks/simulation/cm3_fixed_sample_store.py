"""Read saved CM3 observations; a referenced sample never falls back to RNG."""
from __future__ import annotations

import hashlib
import json
from functools import lru_cache
from pathlib import Path
from typing import Any, Mapping

import torch


def verify_fixed_audit(root: Path, manifest: Mapping[str, Any], audit: Mapping[str, Any]) -> None:
    contract = manifest.get("fixed_sample_contract")
    if not contract:
        return
    if audit.get("fixed_sample_ledger_sha256") != contract["sample_ledger_sha256"]:
        raise RuntimeError("fixed sample audit belongs to a different sample ledger")
    if audit.get("fixed_manifest_sha256") != hashlib.sha256((root / "manifest.json").read_bytes()).hexdigest():
        raise RuntimeError("fixed sample manifest changed after read audit")
    if not all(audit.get(key) is True for key in (
            "all_saved_files_and_tensor_hashes_verified", "saved_windows_match_original_runtime",
            "mutated_spec_rejected", "no_regeneration_fallback", "full_route_extent_verified",
            "all_saved_windows_owned", "full_points_match_owned_saved_observations")):
        raise RuntimeError("fixed sample actual-read audit is incomplete")
    if manifest.get("geometry_policy") == "resolvable_straights_v1":
        if (audit.get("all_raw_segment_support_audited") is not True
                or audit.get("network_grid_interpolated_from_saved_raw_measurements") is not True
                or audit.get("minimum_raw_segment_points", 0) < 2):
            raise RuntimeError("saved raw measurements and interpolation audit is incomplete")


def spec_hash(spec: Mapping[str, Any]) -> str:
    canonical = {key: value for key, value in spec.items()
                 if not key.startswith("_") and not key.startswith("fixed_sample")}
    return hashlib.sha256(json.dumps(canonical, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def content_hash(sample: Mapping[str, Any]) -> str:
    digest = hashlib.sha256()
    for key, value in sorted(sample.items()):
        digest.update(key.encode())
        if isinstance(value, torch.Tensor):
            value = value.detach().cpu().contiguous()
            digest.update(str(value.dtype).encode())
            digest.update(str(tuple(value.shape)).encode())
            digest.update(value.numpy().tobytes())
        else:
            digest.update(json.dumps(value, sort_keys=True).encode())
    return digest.hexdigest()


@lru_cache(maxsize=8)
def _read(path: str, expected_sha256: str | None) -> dict:
    file = Path(path)
    if expected_sha256:
        actual = hashlib.sha256(file.read_bytes()).hexdigest()
        if actual != expected_sha256:
            raise RuntimeError(f"fixed sample file hash mismatch: {file}")
    payload = torch.load(file, map_location="cpu", weights_only=False)
    if payload.get("format") != "cm3_fixed_observations_v1":
        raise RuntimeError(f"unsupported fixed sample format: {file}")
    samples = [payload["sample"], *payload["windows"]]
    if [content_hash(sample) for sample in samples] != payload["content_hashes"]:
        raise RuntimeError(f"fixed sample tensor hash mismatch: {file}")
    return payload


def load_fixed_sample(spec: Mapping[str, Any], *, output_points=None,
                      grid_interval_m=None, line_sampling_interval_m=50.0,
                      curve_sampling_interval_m=20.0, window_length_m=None,
                      window_overlap_ratio=0.2) -> dict:
    payload = _read(str(spec["fixed_sample_path"]), spec.get("fixed_sample_sha256"))
    if spec_hash(spec) != payload["spec_sha256"]:
        raise RuntimeError(f"fixed sample belongs to different spec: {spec['route_id']}")
    if window_length_m is None:
        # Full-route length may exceed 1201 points; consumers must not resample
        # or silently truncate the immutable observation sequence.
        return dict(payload["sample"])
    expected = dict(output_points=output_points, grid_interval_m=grid_interval_m,
                    line_sampling_interval_m=line_sampling_interval_m,
                    curve_sampling_interval_m=curve_sampling_interval_m,
                    window_length_m=window_length_m, window_overlap_ratio=window_overlap_ratio)
    for key, value in expected.items():
        if value is not None and float(value) != float(payload["window_config"][key]):
            raise RuntimeError(f"fixed sample window config mismatch: {key}")
    index = int(spec.get("_window_index", 0))
    if not 0 <= index < len(payload["windows"]):
        raise RuntimeError(f"fixed sample window index outside saved coverage: {index}")
    return dict(payload["windows"][index])
