from __future__ import annotations
import hashlib
import math
import random
from typing import Any, Mapping, Sequence
from . import cm3_route_specs_runtime_v5 as v5

POLICY = "p95_small_radius_dense_difficult20k_v1"


FAMILY = "small_radius_dense"


SMALL_RADIUS_LIMIT_M = 1000.0


LARGE_TURN_MIN_DEG = 80.0


SMALL_RADIUS_FRACTION = 0.60


SMALL_RADIUS_LARGE_TURN_FRACTION = 0.40


LARGE_TURN_RANGE_DEG = (82.0, 102.0)


CURVE_LENGTH_FRACTION_RANGE = (0.52, 0.60)


MAX_TURN_DEG = 105.0


SMALL_RADIUS_ANCHORS_M = (450.0, 450.0, 500.0, 500.0, 550.0, 550.0, 600.0, 650.0, 700.0, 800.0, 900.0)


SPECIAL_SMALL_RADIUS_ANCHORS_M = (550.0, 550.0, 600.0, 600.0, 650.0, 700.0, 800.0, 900.0)


OTHER_RADIUS_ANCHORS_M = (1000.0, 1200.0, 1400.0, 1600.0, 2000.0, 2500.0, 3000.0)


LARGE_RADIUS_ANCHORS_M = (4000.0, 4500.0, 5000.0)


def _stable_int(*parts: Any) -> int:
    payload = "|".join(str(part) for part in parts).encode("utf-8")
    return int.from_bytes(hashlib.sha256(payload).digest()[:8], "big")


def _distributed_indices(count: int, selected: int, seed: int) -> list[int]:
    if selected <= 1:
        return [seed % count]
    return sorted({round(index * (count - 1) / (selected - 1)) for index in range(selected)})


def _selected_indices(count: int, selected: int, pattern: str, seed: int) -> list[int]:
    if pattern == "hard_clustered":
        start = seed % max(1, count - selected + 1)
        return list(range(start, start + selected))
    if pattern == "hard_distributed":
        values = _distributed_indices(count, selected, seed)
        if len(values) != selected:
            raise RuntimeError("distributed selector lost an index")
        return values
    return sorted(
        range(count),
        key=lambda index: (_stable_int(POLICY, seed, "target", index), index),
    )[:selected]


def _jittered_anchor(rng: random.Random, anchors: Sequence[float]) -> float:
    anchor = float(anchors[rng.randrange(len(anchors))])
    return min(5000.0, max(300.0, anchor * rng.uniform(0.985, 1.015)))


def _circle_for_turn(radius: float, spiral: float, turn_deg: float) -> float:
    circle = radius * math.radians(turn_deg) - spiral
    if not 35.0 <= circle <= 2200.0:
        raise RuntimeError(
            f"circle outside 35..2200 m: R={radius} Ls={spiral} turn={turn_deg} Lc={circle}"
        )
    return circle


def _bounded_turn(
    rng: random.Random,
    radius: float,
    spiral: float,
    requested_low: float,
    requested_high: float,
) -> float:
    feasible_low = math.degrees((35.0 + spiral) / radius) + 0.05
    feasible_high = math.degrees((2200.0 + spiral) / radius) - 0.05
    low = max(requested_low, feasible_low)
    high = min(requested_high, feasible_high, MAX_TURN_DEG)
    if high < low:
        midpoint = 0.5 * (feasible_low + min(feasible_high, MAX_TURN_DEG))
        if not feasible_low <= midpoint <= min(feasible_high, MAX_TURN_DEG):
            raise RuntimeError("no feasible turn for the generated radius and spiral")
        return midpoint
    return rng.uniform(low, high)


def _fit_straights(
    source: Sequence[float], target_sum: float, fixed: Mapping[int, float],
) -> list[float]:
    count = len(source)
    lower = [60.0] * count
    upper = [1800.0] * count
    upper[0] = 3200.0
    upper[-1] = 2600.0
    result = [0.0] * count
    free = [index for index in range(count) if index not in fixed]
    for index, value in fixed.items():
        if not lower[index] <= value <= upper[index]:
            raise RuntimeError("fixed straight is outside the geometry contract")
        result[index] = float(value)
    remaining = float(target_sum) - sum(result)
    minimum = sum(lower[index] for index in free)
    maximum = sum(upper[index] for index in free)
    if remaining < minimum - 1.0e-7 or remaining > maximum + 1.0e-7:
        raise RuntimeError(
            f"requested straight total is infeasible: {remaining} not in [{minimum}, {maximum}]"
        )
    if not free:
        return result
    low_scale, high_scale = 0.0, 1.0
    while sum(min(upper[i], max(lower[i], source[i] * high_scale)) for i in free) < remaining:
        high_scale *= 2.0
    for _ in range(80):
        scale = 0.5 * (low_scale + high_scale)
        value = sum(min(upper[i], max(lower[i], source[i] * scale)) for i in free)
        if value < remaining:
            low_scale = scale
        else:
            high_scale = scale
    scale = 0.5 * (low_scale + high_scale)
    for index in free:
        result[index] = min(upper[index], max(lower[index], source[index] * scale))
    correction = target_sum - sum(result)
    for index in free:
        candidate = result[index] + correction
        if lower[index] - 1.0e-8 <= candidate <= upper[index] + 1.0e-8:
            result[index] = candidate
            correction = 0.0
            break
    if abs(correction) > 1.0e-5:
        raise RuntimeError("straight fitting did not converge")
    return result


def _build_geometry(meta: Mapping[str, Any]) -> tuple[dict[str, Any], dict[str, Any]]:
    unit_count = int(meta["unit_count"])
    seed = int(meta["geometry_seed"])
    pattern = str(meta["composition_pattern"])
    special = bool(meta["low_speed_special"])
    rng = random.Random(_stable_int(POLICY, seed, "geometry"))
    seed_spec = {
        "schema_version": 5,
        "geometry_seed": seed,
        "unit_count": unit_count,
        "max_units": max(40, unit_count),
        "difficulty_profile": "regular",
        "composition_pattern": pattern,
        "hard_unit_placement": meta["hard_unit_placement"],
        "minimum_design_radius_m": 500.0,
        "radius_sampling_policy": "small_radius_focus_v2",
        "operating_scenario": "conventional_mainline",
        "design_speed_kmh": 80,
        "difficult_terrain": False,
        "small_radius_unit_count": 0,
        "geometry_policy": "resolvable_straights_v1",
    }
    base = v5.geometry_from_spec(seed_spec)
    source_lines = [float(value) for value in base.lengths[::4].tolist()]
    spirals = [float(base.lengths[4 * index + 1]) for index in range(unit_count)]
    signs = [float(value) for value in base.signs.tolist()]

    target_count = max(1, int(math.ceil(unit_count * SMALL_RADIUS_LARGE_TURN_FRACTION)))
    small_count = max(target_count, int(math.ceil(unit_count * SMALL_RADIUS_FRACTION)))
    target_indices = _selected_indices(unit_count, target_count, pattern, seed)
    target_set = set(target_indices)
    remaining = [index for index in range(unit_count) if index not in target_set]
    remaining.sort(key=lambda index: (_stable_int(POLICY, seed, "small", index), index))
    small_set = target_set | set(remaining[: small_count - target_count])
    special_index = target_indices[_stable_int(POLICY, seed, "special") % len(target_indices)]

    non_small = [index for index in range(unit_count) if index not in small_set]
    large_radius_set: set[int] = set()
    if pattern == "consecutive_large_radius" and non_small:
        wanted = min(len(non_small), max(1, unit_count // 4))
        for start in range(0, max(1, unit_count - wanted + 1)):
            run = list(range(start, start + wanted))
            if all(index in non_small for index in run):
                large_radius_set = set(run)
                break
        if not large_radius_set:
            large_radius_set = set(non_small[:wanted])
    elif pattern == "large_radius_short_straight" and non_small:
        large_radius_set = {non_small[_stable_int(POLICY, seed, "large") % len(non_small)]}

    radii: list[float] = []
    circles: list[float] = []
    turns: list[float] = []
    for index in range(unit_count):
        spiral = spirals[index]
        if index in target_set:
            if special and index == special_index:
                radius = 307.5
            else:
                anchors = SPECIAL_SMALL_RADIUS_ANCHORS_M if special else SMALL_RADIUS_ANCHORS_M
                radius = _jittered_anchor(rng, anchors)
            turn = rng.uniform(*LARGE_TURN_RANGE_DEG)
        elif index in small_set:
            anchors = SPECIAL_SMALL_RADIUS_ANCHORS_M if special else SMALL_RADIUS_ANCHORS_M
            radius = _jittered_anchor(rng, anchors)
            spiral = min(spiral, max(35.0, radius * math.radians(20.0) - 35.0))
            spirals[index] = spiral
            turn = _bounded_turn(rng, radius, spiral, 20.0, 35.0)
        else:
            anchors = LARGE_RADIUS_ANCHORS_M if index in large_radius_set else OTHER_RADIUS_ANCHORS_M
            radius = _jittered_anchor(rng, anchors)
            turn = _bounded_turn(rng, radius, spiral, 10.0, 28.0)
        radii.append(radius)
        turns.append(turn)
        circles.append(_circle_for_turn(radius, spiral, turn))

    curve_sum = sum(2.0 * spiral + circle for spiral, circle in zip(spirals, circles))
    curve_fraction = rng.uniform(*CURVE_LENGTH_FRACTION_RANGE)
    straight_sum = curve_sum * (1.0 - curve_fraction) / curve_fraction
    fixed: dict[int, float] = {}
    if pattern == "large_radius_short_straight":
        if unit_count == 1:
            line_index = _stable_int(POLICY, seed, "short-line") % 2
        else:
            line_index = 1 + _stable_int(POLICY, seed, "short-line") % (unit_count - 1)
        fixed[line_index] = rng.uniform(60.0, 150.0)
    lines = _fit_straights(source_lines, straight_sum, fixed)

    lengths: list[float] = []
    for index in range(unit_count):
        lengths.extend((lines[index], spirals[index], circles[index], spirals[index]))
    lengths.append(lines[-1])
    actual_fraction = 1.0 - sum(lines) / sum(lengths)
    explicit = {
        "format": "cm3_explicit_joint_geometry_v1",
        "geometry_seed": seed,
        "family": FAMILY,
        "source": POLICY,
        "lengths_m": lengths,
        "radii_m": radii,
        "signs": signs,
    }
    metrics = {
        "small_radius_large_turn_selected_indices": target_indices,
        "small_radius_large_turn_unit_count": sum(
            radius < SMALL_RADIUS_LIMIT_M and turn >= LARGE_TURN_MIN_DEG
            for radius, turn in zip(radii, turns)
        ),
        "small_radius_unit_count_lt_1000": sum(radius < SMALL_RADIUS_LIMIT_M for radius in radii),
        "curve_length_fraction": actual_fraction,
        "total_absolute_turn_deg": sum(turns),
        "low_speed_special_index": special_index if special else None,
    }
    return explicit, metrics
