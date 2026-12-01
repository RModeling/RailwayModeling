"""Differentiable route geometry operations used by the full M70 forward pass."""

from __future__ import annotations

from dataclasses import dataclass
from types import SimpleNamespace
import math

import torch


@dataclass(frozen=True)
class GeometryConfig:
    """Action-to-geometry scales stored with the trained networks."""

    max_pi_tangent_m: float = 12.0
    max_pi_normal_m: float = 3.0
    max_log_radius: float = 0.35
    max_log_spiral: float = 0.40


def normalize(x: torch.Tensor, eps: float = 1.0e-12) -> torch.Tensor:
    return x / x.norm(dim=-1, keepdim=True).clamp_min(eps)


def cross(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def left_normal(x: torch.Tensor) -> torch.Tensor:
    return torch.stack((-x[..., 1], x[..., 0]), dim=-1)


def spiral_point(anchor, direction, a, station, sign):
    direction = normalize(direction)
    a2 = a.square().clamp_min(1.0e-18)
    a4 = a2.square()
    a6 = a4 * a2
    x = station - station.pow(5) / (40.0 * a4)
    y = sign * (station.pow(3) / (6.0 * a2) - station.pow(7) / (336.0 * a6))
    perpendicular = torch.stack((direction[..., 1], -direction[..., 0]), dim=-1)
    return anchor + x[..., None] * direction - y[..., None] * perpendicular


def transition_tangent(radius, spiral, delta):
    radius = radius.abs().clamp_min(1.0e-12)
    p = spiral.square() / (24.0 * radius)
    q = spiral / 2.0 - spiral.pow(3) / (240.0 * radius.square())
    return (radius + p) * torch.tan(delta.abs() / 2.0) + q


def _original_transition(radius, delta, desired, entry, exit_):
    """Vectorized v25 continuous feasibility clamp with its identity STE."""
    r = radius.detach().abs().double()
    d = delta.detach().abs().double()
    requested = desired.detach().abs().clamp_min(0.1).double()
    en = entry.detach().double()
    ex = exit_.detach().double()
    finite = (
        torch.isfinite(r) & torch.isfinite(d) & torch.isfinite(en) & torch.isfinite(ex)
    )
    valid = finite & (r > 1.0e-6) & (d > 1.0e-8) & (en > 1.0e-6) & (ex > 1.0e-6)
    maximum = 2.0 * r * d * 0.98
    value = torch.where(
        torch.isfinite(maximum) & (maximum > 1.0e-6),
        torch.minimum(requested, maximum * 0.5),
        requested,
    )

    def tangent(length):
        p = length.square() / (24.0 * r)
        q = length / 2.0 - length.pow(3) / (240.0 * r.square())
        return (r + p) * torch.tan(d / 2.0) + q

    def clamp_available(current, available):
        limit = (available - 0.05).clamp_min(0.0)
        needs_clamp = tangent(current) > limit
        low = torch.zeros_like(current)
        high = current
        for _ in range(80):
            middle = 0.5 * (low + high)
            fits = tangent(middle) <= limit
            low = torch.where(fits, middle, low)
            high = torch.where(fits, high, middle)
        return torch.where(needs_clamp, low.clamp_min(0.1), current)

    value = clamp_available(clamp_available(value, en), ex)
    target = torch.where(valid, value.clamp_min(0.1), requested).to(desired.dtype)
    desired_safe = desired.abs().clamp_min(0.1)
    return desired_safe + (target - desired_safe).detach()


def fast_transition(radius, delta, desired, entry, exit_):
    # Exact common case: the original runs 160 bisection rounds even when
    # neither available tangent needs clamping. Preserve its identity STE.
    r = radius.detach().abs().double()
    d = delta.detach().abs().double()
    requested = desired.detach().abs().clamp_min(0.1).double()
    en = entry.detach().double()
    ex = exit_.detach().double()
    maximum = 2.0 * r * d * 0.98
    value = torch.where(
        torch.isfinite(maximum) & (maximum > 1e-6),
        torch.minimum(requested, maximum * 0.5),
        requested,
    )
    valid = (
        torch.isfinite(r)
        & torch.isfinite(d)
        & torch.isfinite(en)
        & torch.isfinite(ex)
        & (r > 1e-6)
        & (d > 1e-8)
        & (en > 1e-6)
        & (ex > 1e-6)
    )
    tangent = transition_tangent(r, value, d)
    if bool(
        (
            (tangent <= (en - 0.05).clamp_min(0))
            & (tangent <= (ex - 0.05).clamp_min(0))
        ).all()
    ):
        target = torch.where(valid, value.clamp_min(0.1), requested).to(desired.dtype)
        safe = desired.abs().clamp_min(0.1)
        return safe + (target - safe).detach()
    return _original_transition(radius, delta, desired, entry, exit_)


def append_element(
    records, start, end, length, center, radius, ccw, a, sign, direction
):
    for key, value in zip(
        ("starts", "ends", "lengths", "centers", "radii", "ccw", "aa", "signs", "dirs"),
        (start, end, length, center, radius, ccw, a, sign, direction),
    ):
        records[key].append(value)


def construct_elements(raw: torch.Tensor, bucket: "Bucket") -> dict[str, torch.Tensor]:
    """Build B independent 4U+1 chains, looping only over chain depth U."""
    action = torch.tanh(raw)
    base_pi = bucket.base_pi
    previous = torch.cat((bucket.start[:, None], base_pi[:, :-1]), dim=1)
    following = torch.cat((base_pi[:, 1:], bucket.end[:, None]), dim=1)
    incoming = normalize(base_pi - previous)
    outgoing = normalize(following - base_pi)
    frame = incoming + outgoing
    frame = torch.where(
        (frame.norm(dim=-1, keepdim=True) <= 1.0e-9).expand_as(frame), incoming, frame
    )
    frame = normalize(frame)
    pi = (
        base_pi
        + bucket.config.max_pi_tangent_m * action[..., 0, None] * frame
        + bucket.config.max_pi_normal_m * action[..., 1, None] * left_normal(frame)
    )
    radii = bucket.base_radius * torch.exp(
        bucket.config.max_log_radius * action[..., 2]
    )
    requested = bucket.base_spiral * torch.exp(
        bucket.config.max_log_spiral * action[..., 3]
    )
    records = {
        key: []
        for key in (
            "starts",
            "ends",
            "lengths",
            "centers",
            "radii",
            "ccw",
            "aa",
            "signs",
            "dirs",
        )
    }
    zero = radii.new_zeros(bucket.batch)
    false = torch.zeros(bucket.batch, dtype=torch.bool, device=bucket.device)
    previous_phz = None

    for unit in range(bucket.units):
        p1 = bucket.start if previous_phz is None else previous_phz
        current_pi = pi[:, unit]
        p2 = pi[:, unit + 1] if unit + 1 < bucket.units else bucket.end
        entry_vector = current_pi - p1
        exit_vector = p2 - current_pi
        entry_length = entry_vector.norm(dim=-1)
        exit_length = exit_vector.norm(dim=-1)
        entry_direction = normalize(entry_vector)
        exit_direction = normalize(exit_vector)
        dot = (entry_direction * exit_direction).sum(dim=-1).clamp(-1.0, 1.0)
        delta = torch.acos(dot) * torch.where(
            cross(entry_direction, exit_direction) < 0.0, -1.0, 1.0
        )
        radius = radii[:, unit].abs().clamp_min(1.0e-6)
        spiral = fast_transition(
            radius, delta, requested[:, unit], entry_length, exit_length
        )
        tangent = transition_tangent(radius, spiral, delta)
        pzh = current_pi - tangent[:, None] * entry_direction
        phz = current_pi + tangent[:, None] * exit_direction
        forward = p2 - p1
        entry_sign = torch.where(cross(entry_direction, forward) > 0.0, 1.0, -1.0)
        aa = torch.sqrt((radius * spiral).clamp_min(1.0e-18))
        phy = spiral_point(pzh, entry_direction, aa, spiral, entry_sign)
        exit_back = -exit_direction
        exit_sign = torch.where(cross(exit_back, -forward) < 0.0, -1.0, 1.0)
        pyh = spiral_point(phz, exit_back, aa, spiral, exit_sign)
        chord = pyh - phy
        chord_length = chord.norm(dim=-1).clamp_min(1.0e-12)
        raw_normal = left_normal(chord)
        chord_normal = torch.where(
            ((entry_direction * raw_normal).sum(dim=-1, keepdim=True) > 0.0).expand_as(
                raw_normal
            ),
            -raw_normal,
            raw_normal,
        )
        chord_normal = normalize(chord_normal)
        offset = torch.sqrt(
            (radius.square() - (0.5 * chord_length).square()).clamp_min(1.0e-18)
        )
        center = 0.5 * (phy + pyh) + chord_normal * offset[:, None]
        is_ccw = cross(entry_direction, chord) > 0.0
        start_angle = torch.atan2(phy[:, 1] - center[:, 1], phy[:, 0] - center[:, 0])
        end_angle = torch.atan2(pyh[:, 1] - center[:, 1], pyh[:, 0] - center[:, 0])
        span = (start_angle - end_angle).abs()
        arc_length = radius * torch.where(span > math.pi, 2.0 * math.pi - span, span)
        append_element(
            records,
            p1,
            pzh,
            (pzh - p1).norm(dim=-1),
            p1,
            zero,
            false,
            zero,
            zero,
            entry_direction,
        )
        append_element(
            records, pzh, phy, spiral, pzh, zero, false, aa, entry_sign, entry_direction
        )
        append_element(
            records,
            phy,
            pyh,
            arc_length,
            center,
            radius,
            is_ccw,
            zero,
            zero,
            entry_direction,
        )
        append_element(
            records, pyh, phz, spiral, pyh, zero, false, aa, exit_sign, exit_back
        )
        previous_phz = phz

    append_element(
        records,
        previous_phz,
        bucket.end,
        (bucket.end - previous_phz).norm(dim=-1),
        previous_phz,
        zero,
        false,
        zero,
        zero,
        normalize(bucket.end - previous_phz),
    )
    return {key: torch.stack(values, dim=1) for key, values in records.items()}


def adaptive_spiral_search(points, anchor, direction, a, length, sign, sample_counts):
    # Same per-point coarse grids and golden refinement as the original kernel;
    # only the batch grouping changes. Padding never enters the minimum.
    sample_counts = sample_counts.to(torch.long)
    slots = torch.arange(
        int(sample_counts.max()) + 1, device=points.device, dtype=points.dtype
    )
    fractions = slots[None, :] / sample_counts[:, None]
    stations = fractions * length[:, None]
    candidates = spiral_point(
        anchor[:, None, :], direction[:, None, :], a[:, None], stations, sign[:, None]
    )
    coarse = (points[:, None, :] - candidates).square().sum(-1)
    coarse = coarse.masked_fill(slots[None, :] > sample_counts[:, None], torch.inf)
    index = coarse.argmin(1)
    best = coarse.gather(1, index[:, None]).squeeze(1)
    left = (index - 1).clamp_min(0).to(points.dtype) / sample_counts * length
    right = (
        torch.minimum(index + 1, sample_counts).to(points.dtype)
        / sample_counts
        * length
    )
    golden = 0.6180339887498948482

    def evaluate(first, second):
        stations = torch.cat((first, second))
        candidates = spiral_point(
            torch.cat((anchor, anchor)),
            torch.cat((direction, direction)),
            torch.cat((a, a)),
            stations,
            torch.cat((sign, sign)),
        )
        distances = (torch.cat((points, points)) - candidates).square().sum(-1)
        return distances[: len(first)], distances[len(first) :]

    x1 = right - golden * (right - left)
    x2 = left + golden * (right - left)
    f1, f2 = evaluate(x1, x2)
    for _ in range(20):
        take = f1 > f2
        new_left = torch.where(take, x1, left)
        new_right = torch.where(take, right, x2)
        old_x1, old_x2, old_f1, old_f2 = x1, x2, f1, f2
        x1 = torch.where(take, old_x2, new_right - golden * (new_right - new_left))
        x2 = torch.where(take, new_left + golden * (new_right - new_left), old_x1)
        ef1, ef2 = evaluate(x1, x2)
        f1 = torch.where(take, old_f2, ef1)
        f2 = torch.where(take, ef2, old_f1)
        left, right = new_left, new_right
    return torch.minimum(best, torch.minimum(f1, f2))


def batched_distances(bucket, elements):
    lengths = elements["lengths"]
    cumulative = torch.cumsum(lengths, dim=1)
    fitted = lengths.sum(dim=1)
    cumulative = torch.cat((cumulative[:, :-1], fitted[:, None]), dim=1)
    station = (bucket.mileages - bucket.mileages[:, :1]).clamp_min(0.0)
    station = torch.minimum(station, fitted[:, None])
    indices = (
        (station[..., None] <= cumulative[:, None, :]).to(torch.long).argmax(dim=-1)
    )
    last_slot = (bucket.counts - 1).clamp_min(0)
    input_span = (
        bucket.mileages.gather(1, last_slot[:, None]).squeeze(1) - bucket.mileages[:, 0]
    )
    pair_valid = (
        torch.arange(bucket.max_points - 1, device=bucket.device)[None, :]
        < (bucket.counts - 1)[:, None]
    )
    sorted_mileage = torch.all(
        (~pair_valid) | (bucket.mileages[:, 1:] >= bucket.mileages[:, :-1]), dim=1
    ) & (bucket.counts > 1)
    tolerance = torch.maximum(
        input_span.abs() * 1.0e-4, input_span.new_full(input_span.shape, 0.05)
    )
    mileage_compatible = (
        sorted_mileage & (input_span > 0.0) & ((fitted - input_span).abs() <= tolerance)
    )
    nodes = torch.cat((elements["starts"], elements["ends"][:, -1:, :]), dim=1)
    nearest = (
        (bucket.points[:, :, None, :] - nodes[:, None, :, :])
        .square()
        .sum(dim=-1)
        .detach()
        .argmin(dim=-1)
    )
    fallback = nearest.clamp_max(lengths.shape[1] - 1)
    row_ids = torch.arange(bucket.batch, device=bucket.device)[:, None].expand_as(
        nearest
    )
    node = nodes[row_ids, nearest.clamp_max(nodes.shape[1] - 1)]
    previous = nodes[row_ids, (nearest - 1).clamp_min(0)]
    interior = bucket.valid & (nearest > 0) & (nearest + 1 < nodes.shape[1])
    use_previous = ((bucket.points - node) * (previous - node)).sum(dim=-1) > 0.0
    fallback = fallback - (interior & use_previous).to(fallback.dtype)
    indices = torch.where(mileage_compatible[:, None], indices, fallback).clamp(
        0, lengths.shape[1] - 1
    )

    positions = torch.nonzero(bucket.valid, as_tuple=False)
    rows, slots = positions[:, 0], positions[:, 1]
    points = bucket.points[rows, slots]
    element_ids = indices[rows, slots]
    starts = elements["starts"][rows, element_ids]
    ends = elements["ends"][rows, element_ids]
    segment = ends - starts
    length_sq = segment.square().sum(dim=-1).clamp_min(1.0e-12)
    t = ((points - starts) * segment).sum(dim=-1) / length_sq
    projection = starts + t.clamp(0.0, 1.0)[:, None] * segment
    line_sq = (points - projection).square().sum(dim=-1)

    centers = elements["centers"][rows, element_ids]
    vector = points - centers
    radial_distance = vector.norm(dim=-1).clamp_min(1.0e-12)
    radii = elements["radii"][rows, element_ids]
    angle = torch.atan2(vector[:, 1], vector[:, 0])
    start_angle = torch.atan2(
        starts[:, 1] - centers[:, 1], starts[:, 0] - centers[:, 0]
    )
    end_angle = torch.atan2(ends[:, 1] - centers[:, 1], ends[:, 0] - centers[:, 0])
    positive = lambda first, second: torch.remainder(second - first, 2.0 * math.pi)
    ccw = elements["ccw"][rows, element_ids]
    on_arc = torch.where(
        ccw,
        positive(start_angle, angle) <= positive(start_angle, end_angle) + 1.0e-9,
        positive(angle, start_angle) <= positive(end_angle, start_angle) + 1.0e-9,
    )
    radial_sq = (radial_distance - radii.abs()).square()
    endpoint_sq = torch.minimum(
        (points - starts).square().sum(dim=-1),
        (points - ends).square().sum(dim=-1),
    )
    arc_sq = torch.where(on_arc.detach(), radial_sq, endpoint_sq)
    kind = element_ids.remainder(4)
    squared = torch.where(
        kind == 0, line_sq, torch.where(kind == 2, arc_sq, torch.zeros_like(line_sq))
    )
    spiral = (kind == 1) | (kind == 3)
    if bool(spiral.any()):
        sample_counts = (
            torch.ceil(elements["lengths"][rows, element_ids].detach() / 0.25)
            .to(torch.long)
            .clamp(64, 1200)
        )
        take = spiral
        entry = kind[take] == 1
        anchor = torch.where(entry[:, None], starts[take], ends[take])
        squared[take] = adaptive_spiral_search(
            points[take],
            anchor,
            elements["dirs"][rows[take], element_ids[take]],
            elements["aa"][rows[take], element_ids[take]],
            elements["lengths"][rows[take], element_ids[take]],
            elements["signs"][rows[take], element_ids[take]],
            sample_counts[take],
        )
    output = bucket.points.new_zeros(bucket.points.shape[:2])
    output[rows, slots] = torch.sqrt(squared.clamp_min(1.0e-24))
    return output, indices, fitted


def bucket(records, physics, device):
    """Pack same-unit-count routes and retain each original observation's mileage."""
    units = records[0]["unit_count"]
    if any(record["unit_count"] != units for record in records):
        raise ValueError("Group routes with the same number of units before inference.")
    counts = torch.tensor([len(record["station"]) for record in records], device=device)
    slots = int(counts.max())
    batch = len(records)
    points = torch.zeros(batch, slots, 2, dtype=torch.float64, device=device)
    miles = torch.zeros(batch, slots, dtype=torch.float64, device=device)
    for i, record in enumerate(records):
        size = len(record["station"])
        points[i, :size] = record["points"].to(device)
        miles[i, :size] = record["station"].to(device)
    geometry = {
        key: torch.stack([record["q"][key] for record in records]).to(device)
        for key in (
            "pi_xy",
            "radius_values",
            "spiral_values",
            "start_point",
            "end_point",
        )
    }
    span = miles.gather(1, (counts - 1)[:, None]).squeeze(1) - miles[:, 0]
    if not bool(torch.isfinite(span).all() and (span > 0).all()):
        raise ValueError("Observation mileage must have a finite positive span.")
    return SimpleNamespace(
        units=units,
        batch=batch,
        max_points=slots,
        config=physics,
        device=device,
        points=points,
        mileages=miles,
        counts=counts,
        valid=torch.arange(slots, device=device)[None, :] < counts[:, None],
        base_pi=geometry["pi_xy"],
        base_radius=geometry["radius_values"],
        base_spiral=geometry["spiral_values"],
        start=geometry["start_point"],
        end=geometry["end_point"],
        mileage_span=span,
        mileage_tolerance=torch.maximum(
            span.abs() * 1e-4, span.new_full(span.shape, 0.05)
        ),
    )
