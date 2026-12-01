from __future__ import annotations

import random
from typing import Any, Mapping
import torch
from . import cm3_route_specs_runtime_v11_blind5020_random_internal2 as runtime

SUPPORT_FEATURE_NAMES = (
    "raw_gap_excess",
    "nearest_raw_anchor_distance",
    "inside_route",
)


def _stable_int(*parts: Any) -> int:
    import hashlib

    payload = "|".join(str(part) for part in parts).encode("utf-8")
    return int.from_bytes(hashlib.sha256(payload).digest()[:8], "big")


def _missing_gap_fraction(spec: Mapping[str, Any]) -> tuple[float, float] | None:
    settings = runtime._observation_settings(
        spec,
        random.Random(int(spec["observation_seed"])),
    )
    if not bool(settings["missing"]):
        return None
    generator = torch.Generator(device="cpu")
    generator.manual_seed(int(spec["observation_seed"]) ^ 0xA11CE)
    centre = 0.15 + 0.70 * float(torch.rand((), generator=generator))
    width = 0.025 + 0.065 * float(torch.rand((), generator=generator))
    return centre, width


def support_features_for_spec(
    spec: Mapping[str, Any],
    *,
    grid_interval_m: float,
    line_sampling_interval_m: float,
    curve_sampling_interval_m: float,
    window_length_m: float,
    window_overlap_ratio: float,
) -> torch.Tensor:
    """Return fixed-grid observation support evidence for one route window."""
    if spec.get("fixed_sample_path"):
        sample = runtime.generate_route(
            spec, grid_interval_m=grid_interval_m,
            line_sampling_interval_m=line_sampling_interval_m,
            curve_sampling_interval_m=curve_sampling_interval_m,
            window_length_m=window_length_m,
            window_overlap_ratio=window_overlap_ratio,
        )
        return sample["observation_support"]
    geometry = runtime.geometry_from_spec(spec)
    if hasattr(runtime, "_raw_sample_mileages_for_spec"):
        raw_m = runtime._raw_sample_mileages_for_spec(
            spec,
            geometry,
            line_interval_m=float(line_sampling_interval_m),
            curve_interval_m=float(curve_sampling_interval_m),
        )
    else:
        raw_m = runtime._raw_sample_mileages(
            geometry,
            line_interval_m=float(line_sampling_interval_m),
            curve_interval_m=float(curve_sampling_interval_m),
        )
    missing = _missing_gap_fraction(spec)
    if missing is not None and raw_m.numel() > 8:
        centre, width = missing
        left = max(0.01, centre - width / 2.0) * geometry.total_m
        right = min(0.99, centre + width / 2.0) * geometry.total_m
        keep = (raw_m <= left) | (raw_m >= right)
        keep[0] = True
        keep[-1] = True
        raw_m = raw_m[keep]

    starts = runtime._window_starts(
        geometry.total_m,
        float(window_length_m),
        float(window_overlap_ratio),
    )
    window_index = int(spec.get("_window_index", 0))
    if not 0 <= window_index < len(starts):
        raise ValueError(
            f"window index {window_index} outside 0..{len(starts) - 1}"
        )
    count = int(round(float(window_length_m) / float(grid_interval_m))) + 1
    precise = spec.get("coordinate_generation_policy") == (
        "curve_midpoint_integration_0p25m_float64_v1"
    )
    absolute_grid = (
        torch.arange(count, dtype=torch.float64 if precise else torch.float32) * float(grid_interval_m)
        + float(starts[window_index])
    )
    inside = absolute_grid <= float(geometry.total_m)
    query = absolute_grid.clamp_max(float(geometry.total_m))
    right = torch.searchsorted(raw_m, query, right=False).clamp(
        1, raw_m.numel() - 1
    )
    left = right - 1
    bracket_gap = raw_m[right] - raw_m[left]
    nearest = torch.minimum((query - raw_m[left]).abs(), (raw_m[right] - query).abs())

    normal_gap = max(
        float(line_sampling_interval_m),
        float(curve_sampling_interval_m),
    )
    gap_excess = ((bracket_gap - normal_gap) / 1000.0).clamp(0.0, 1.0)
    nearest_scaled = (nearest / 500.0).clamp(0.0, 1.0)
    inside_float = inside.to(dtype=torch.float32)
    gap_excess = gap_excess * inside_float
    nearest_scaled = nearest_scaled * inside_float
    # Model feature channels are always float32.  A precision-focused runtime
    # may keep raw stations in float64; do not let that promote the support
    # tensor and conflict with the frozen float32 stage-1 checkpoint.
    return torch.stack((gap_excess, nearest_scaled, inside_float), dim=-1).float()
