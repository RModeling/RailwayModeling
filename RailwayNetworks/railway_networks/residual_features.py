"""Observation-only residual features and coupled geometry sketch."""

from __future__ import annotations

import hashlib
import math

import torch

from . import geometry as bg
from .geometry import bucket


BINS = 16


EDGES = (-120.0, -80.0, -50.0, -30.0, -15.0, 0.0, 15.0, 30.0, 50.0, 80.0, 120.0)


GEOMETRY_NAMES = (
    "log_radius",
    "log_ls",
    "signed_turn",
    "log_arc_length",
    "log_left_straight",
    "log_right_straight",
    "log_curve_length",
    "straight_log_ratio",
    "zh_route_fraction",
    "hz_route_fraction",
    "log_route_length",
    "units_over_40",
    "first_unit",
    "last_unit",
    "previous_log_radius",
    "next_log_radius",
    "previous_log_ls",
    "next_log_ls",
    "previous_turn",
    "next_turn",
    "has_previous",
    "has_next",
    "unit_support_fit_rms_cm",
    "length_error_over_tolerance",
    "route_signed_mean_cm",
    "route_fit_rms_cm",
)


FDIM = 5 * BINS * 4 + 4 * (len(EDGES) - 1) * 4 + len(GEOMETRY_NAMES)


def spiral_projection(points, anchor, direction, aa, length, sign):
    counts = torch.ceil(length / 0.25).long().clamp(64, 1200)
    slots = torch.arange(
        int(counts.max()) + 1, device=points.device, dtype=points.dtype
    )
    stations = slots[None, :] / counts[:, None] * length[:, None]
    candidates = bg.spiral_point(
        anchor[:, None], direction[:, None], aa[:, None], stations, sign[:, None]
    )
    sq = (points[:, None] - candidates).square().sum(-1)
    sq.masked_fill_(slots[None] > counts[:, None], torch.inf)
    index = sq.argmin(1)
    coarse = index.to(points.dtype) / counts * length
    left = (index - 1).clamp_min(0).to(points.dtype) / counts * length
    right = torch.minimum(index + 1, counts).to(points.dtype) / counts * length
    golden = 0.6180339887498948482

    def ev(a, b):
        s = torch.cat((a, b))
        p = bg.spiral_point(
            torch.cat((anchor, anchor)),
            torch.cat((direction, direction)),
            torch.cat((aa, aa)),
            s,
            torch.cat((sign, sign)),
        )
        values = (torch.cat((points, points)) - p).square().sum(-1)
        return values[: len(a)], values[len(a) :]

    x1 = right - golden * (right - left)
    x2 = left + golden * (right - left)
    f1, f2 = ev(x1, x2)
    for _ in range(20):
        take = f1 > f2
        nl = torch.where(take, x1, left)
        nr = torch.where(take, right, x2)
        ox1, ox2, of1, of2 = x1, x2, f1, f2
        x1 = torch.where(take, ox2, nr - golden * (nr - nl))
        x2 = torch.where(take, nl + golden * (nr - nl), ox1)
        a, b = ev(x1, x2)
        f1 = torch.where(take, of2, a)
        f2 = torch.where(take, b, of1)
        left, right = nl, nr
    cs = torch.stack((coarse, x1, x2), 1)
    vs = torch.stack((sq.gather(1, index[:, None]).squeeze(1), f1, f2), 1)
    s = cs.gather(1, vs.argmin(1)[:, None]).squeeze(1)
    foot = bg.spiral_point(anchor, direction, aa, s, sign)
    a2 = aa.square().clamp_min(1e-18)
    dx = 1.0 - s.pow(4) / (8.0 * a2.square())
    dy = sign * (s.square() / (2.0 * a2) - s.pow(6) / (48.0 * a2.pow(3)))
    tangent = bg.normalize(
        dx[:, None] * direction + dy[:, None] * bg.left_normal(direction)
    )
    return foot, tangent, s


def project(points, e, row, eid):
    start, end = e["starts"][row, eid], e["ends"][row, eid]
    length = e["lengths"][row, eid]
    direction = bg.normalize(end - start)
    fraction = (
        ((points - start) * (end - start)).sum(-1)
        / (end - start).square().sum(-1).clamp_min(1e-12)
    ).clamp(0.0, 1.0)
    foot = start + fraction[:, None] * (end - start)
    local = fraction * length
    kind = eid.remainder(4)
    arc = kind == 2
    if bool(arc.any()):
        center = e["centers"][row[arc], eid[arc]]
        radial = bg.normalize(points[arc] - center)
        radius = e["radii"][row[arc], eid[arc]].abs()
        ccw = e["ccw"][row[arc], eid[arc]]
        a = torch.atan2(radial[:, 1], radial[:, 0])
        v0 = start[arc] - center
        v1 = end[arc] - center
        a0 = torch.atan2(v0[:, 1], v0[:, 0])
        a1 = torch.atan2(v1[:, 1], v1[:, 0])
        offset = torch.where(
            ccw,
            torch.remainder(a - a0, 2 * math.pi),
            torch.remainder(a0 - a, 2 * math.pi),
        )
        span = torch.where(
            ccw,
            torch.remainder(a1 - a0, 2 * math.pi),
            torch.remainder(a0 - a1, 2 * math.pi),
        )
        inside = offset <= span + 1e-9
        use_start = (points[arc] - start[arc]).square().sum(-1) <= (
            points[arc] - end[arc]
        ).square().sum(-1)
        endpoint = torch.where(use_start[:, None], start[arc], end[arc])
        af = torch.where(inside[:, None], center + radius[:, None] * radial, endpoint)
        foot[arc] = af
        direction[arc] = (
            bg.left_normal(bg.normalize(af - center))
            * torch.where(ccw, 1.0, -1.0)[:, None]
        )
        local[arc] = torch.where(
            inside, offset * radius, torch.where(use_start, 0.0, length[arc])
        )
    spiral = (kind == 1) | (kind == 3)
    if bool(spiral.any()):
        rs, es = row[spiral], eid[spiral]
        entry = kind[spiral] == 1
        anchor = torch.where(entry[:, None], start[spiral], end[spiral])
        p, tang, s = spiral_projection(
            points[spiral],
            anchor,
            e["dirs"][rs, es],
            e["aa"][rs, es],
            length[spiral],
            e["signs"][rs, es],
        )
        foot[spiral] = p
        direction[spiral] = tang * torch.where(entry, 1.0, -1.0)[:, None]
        local[spiral] = torch.where(entry, s, length[spiral] - s)
    residual = points - foot
    return (residual * bg.left_normal(direction)).sum(-1), residual.norm(dim=-1), local


def bin_statistics(index, count, signed, distance, centered):
    n, s, q, v = [signed.new_zeros(count) for _ in range(4)]
    n.scatter_add_(0, index, torch.ones_like(signed))
    s.scatter_add_(0, index, signed)
    q.scatter_add_(0, index, distance.square())
    v.scatter_add_(0, index, signed * centered)
    div = n.clamp_min(1.0)
    return (
        torch.stack(
            (100 * s / div, 100 * (q / div).sqrt(), torch.log1p(n), 1200 * v / div), -1
        ),
        n,
    )


def observed(r):
    return {
        k: r[k]
        for k in ("q", "points", "station", "base", "unit_count", "route_id", "split")
    }


@torch.no_grad()
def refresh(records, actions, physics, device):
    """Refresh only observed feedback. Geometric projection is stop-gradient.

    Actions remain in the original route frame. Neither q nor raw 1002 features
    is rebased. Statistics retain their original cache definitions, including
    the original within-bin trend, so warm-start normalization stays valid.
    """
    rs = [observed(r) for r in records]
    b = bucket(rs, physics, device)
    a = actions.detach().to(device=device, dtype=torch.float64)
    e = bg.construct_elements(torch.atanh(a.clamp(-0.95, 0.95)), b)
    reference, ids, fitted = bg.batched_distances(b, e)
    positions = torch.nonzero(b.valid, as_tuple=False)
    row, slot = positions[:, 0], positions[:, 1]
    signed, distance, local = project(b.points[row, slot], e, row, ids[row, slot])
    error = float((distance - reference[row, slot]).abs().max())
    if error > 2e-6:
        raise RuntimeError(
            f"online residual projection differs from full-route metric: {error} m"
        )
    sr, dr, lr = [torch.zeros_like(reference) for _ in range(3)]
    sr[row, slot] = signed
    dr[row, slot] = distance
    lr[row, slot] = local
    B, U, N = len(rs), b.units, b.max_points
    E = 4 * U + 1
    lengths = e["lengths"]
    cum = lengths.cumsum(1)
    assigned = lengths.gather(1, ids)
    frac = (lr / assigned.clamp_min(1e-12)).clamp(0.0, 1.0 - 1e-12)
    bins = (frac * BINS).long()
    index = row * (E * BINS) + ids[row, slot] * BINS + bins[row, slot]
    stats, counts = bin_statistics(
        index,
        B * E * BINS,
        signed,
        distance,
        frac[row, slot] * BINS - bins[row, slot] - 0.5,
    )
    if int(counts.sum()) != int(b.counts.sum()):
        raise RuntimeError("online feedback lost or duplicated an original point")
    ep = stats.reshape(B, E, BINS, 4)
    count_e = counts.reshape(B, E, BINS).sum(-1)
    square_e = reference.new_zeros(B * E)
    square_e.scatter_add_(0, row * E + ids[row, slot], distance.square())
    square_e = square_e.reshape(B, E)
    units = torch.arange(U, device=device)
    support = 4 * units[:, None] + torch.arange(5, device=device)[None, :]
    profiles = ep[:, support].reshape(B, U, -1)
    support_count = count_e[:, support].sum(-1)
    support_rmse = (
        square_e[:, support].sum(-1) / support_count.clamp_min(1.0)
    ).sqrt() * 100
    boundary_slots = (
        4 * units[:, None] + torch.arange(4, device=device)[None, :]
    ).flatten()
    boundaries = cum[:, boundary_slots]
    edges = sr.new_tensor(EDGES)
    K = len(EDGES) - 1
    boundary_profiles = []
    # Bound temporary memory for long routes without per-route/per-unit loops.
    for start in range(0, 4 * U, 16):
        chosen_boundaries = boundaries[:, start : start + 16]
        C = chosen_boundaries.shape[1]
        delta = b.mileages[:, None, :] - chosen_boundaries[:, :, None]
        which = torch.bucketize(delta.contiguous(), edges, right=True) - 1
        valid = (which >= 0) & (which < K) & b.valid[:, None, :]
        pos = torch.nonzero(valid, as_tuple=False)
        br, bc, point = pos[:, 0], pos[:, 1], pos[:, 2]
        chosen = which[br, bc, point]
        centered = (delta[br, bc, point] - edges[chosen]) / (
            edges[chosen + 1] - edges[chosen]
        ) - 0.5
        values, _ = bin_statistics(
            (br * C + bc) * K + chosen,
            B * C * K,
            sr[br, point],
            dr[br, point],
            centered,
        )
        boundary_profiles.append(values.reshape(B, C, K, 4))
    neighbors = torch.cat(boundary_profiles, 1).reshape(B, U, -1)
    radius = e["radii"][:, 2::4].abs()
    ls = lengths[:, 1::4]
    entry, exit_ = e["dirs"][:, 1::4], -e["dirs"][:, 3::4]
    turn = torch.atan2(bg.cross(entry, exit_), (entry * exit_).sum(-1))
    logr = torch.log(radius.clamp_min(1e-6) / 1000.0)
    logls = torch.log(ls.clamp_min(1e-6) / 100.0)
    zero = logr.new_zeros(B, 1)
    prev = lambda x: torch.cat((zero, x[:, :-1]), 1)
    next_ = lambda x: torch.cat((x[:, 1:], zero), 1)
    left, right = lengths[:, 0:-1:4], lengths[:, 4::4]
    curve = lengths[:, :-1].reshape(B, U, 4)[:, :, 1:4].sum(-1)
    span = b.mileage_span[:, None]
    expand = lambda x: x.expand(B, U)
    flag = lambda x: expand(x.to(dtype=sr.dtype)[None, :])
    route_signed = sr.sum(1) / b.counts
    route_rmse = (dr.square().sum(1) / b.counts).sqrt()
    scalars = torch.stack(
        (
            logr,
            logls,
            turn,
            torch.log1p(lengths[:, 2::4] / 100.0),
            torch.log1p(left / 100.0),
            torch.log1p(right / 100.0),
            torch.log1p(curve / 100.0),
            torch.log((left + 1.0) / (right + 1.0)),
            cum[:, 0:-1:4] / span,
            cum[:, 3::4] / span,
            expand(torch.log(span / 10000.0)),
            logr.new_full((B, U), U / 40.0),
            flag(units == 0),
            flag(units == U - 1),
            prev(logr),
            next_(logr),
            prev(logls),
            next_(logls),
            prev(turn),
            next_(turn),
            flag(units > 0),
            flag(units + 1 < U),
            support_rmse,
            expand(((fitted - b.mileage_span) / b.mileage_tolerance)[:, None]),
            expand((100 * route_signed)[:, None]),
            expand((100 * route_rmse)[:, None]),
        ),
        -1,
    )
    features = torch.cat((profiles, neighbors, scalars), -1).float()
    if features.shape != (B, U, FDIM) or not bool(torch.isfinite(features).all()):
        raise RuntimeError("invalid refreshed feedback tensor")
    audit = dict(
        projection_max_difference_m=error,
        points=int(b.counts.sum()),
        coverage_once=True,
        fit_cm=100 * (reference.square().mul(b.valid).sum(1) / b.counts).sqrt(),
        feature_count=FDIM,
    )
    return features, audit


PROBES = 16


PROFILE_DIM = 15 * 51 + 26


PHYSICS_DIM = 8 + 48 + 12


def slog(x):
    return x.sign() * torch.log1p(x.abs())


def window_stats(x, y, valid):
    n = valid.sum(-1).double()
    div = n.clamp_min(1)
    mx = (x * valid).sum(-1) / div
    my = (y * valid).sum(-1) / div
    xx = ((x - mx[..., None]).square() * valid).sum(-1)
    xy = ((x - mx[..., None]) * (y - my[..., None]) * valid).sum(-1)
    lo = x.masked_fill(~valid, float("inf")).amin(-1)
    hi = x.masked_fill(~valid, -float("inf")).amax(-1)
    spread = torch.where(n > 0, hi - lo, 0.0).clamp_min(0.0)
    supported = (n >= 2) & (xx / div >= 1e-4)
    effect = torch.where(supported, xy / xx.clamp_min(1e-12) * spread, 0.0)
    rms = (y.square().mul(valid).sum(-1) / div).sqrt()
    sd = ((y - my[..., None]).square().mul(valid).sum(-1) / div).sqrt()
    mean_abs = (y.abs() * valid).sum(-1) / div
    return torch.stack(
        (
            slog(100 * my),
            torch.log1p(100 * rms),
            torch.log1p(100 * sd),
            slog(100 * effect),
            torch.log1p(n),
            torch.log1p(spread / 20),
            slog(mx / 20),
            supported.double(),
            torch.log1p(100 * mean_abs),
        ),
        -1,
    )


@torch.no_grad()
def profiles(records, actions, physics, device):
    rs = [observed(r) for r in records]
    b = bucket(rs, physics, device)
    e = bg.construct_elements(
        torch.atanh(actions.detach().double().clamp(-0.95, 0.95)), b
    )
    d, ids, _ = bg.batched_distances(b, e)
    pos = torch.nonzero(b.valid, as_tuple=False)
    row, slot = pos.unbind(-1)
    signed, projected, _ = project(b.points[row, slot], e, row, ids[row, slot])
    error = float((projected - d[row, slot]).abs().max())
    if error > 2e-6:
        raise RuntimeError("final projection/whole-route distance mismatch")
    residual = torch.zeros_like(d)
    residual[row, slot] = signed
    lengths = e["lengths"]
    ends = lengths.cumsum(1)
    starts = ends - lengths
    anchors = []
    for k, f in (
        (0, 0.2),
        (0, 0.5),
        (0, 0.8),
        (0, 1.0),
        (1, 0.5),
        (1, 1.0),
        (2, 0.25),
        (2, 0.5),
        (2, 0.75),
        (2, 1.0),
        (3, 0.5),
        (3, 1.0),
        (4, 0.2),
        (4, 0.5),
        (4, 0.8),
    ):
        ix = 4 * torch.arange(b.units, device=device) + k
        anchors.append(starts[:, ix] + f * lengths[:, ix])
    anchors = torch.stack(anchors, -1)
    station = b.mileages - b.mileages[:, :1]
    # Padded station entries must be sorted for searchsorted.
    searchable = station.masked_fill(~b.valid, float("inf"))
    insertion = torch.searchsorted(
        searchable.contiguous(), anchors.reshape(len(rs), -1).contiguous(), right=False
    ).reshape_as(anchors)
    candidates = insertion[..., None] + torch.arange(-16, 17, device=device)
    valid = (candidates >= 0) & (candidates < b.counts[:, None, None, None])
    index = candidates.clamp(0, b.max_points - 1)
    rows = torch.arange(len(rs), device=device)[:, None, None, None]
    dx = station[rows, index] - anchors[..., None]
    best = (
        dx.abs()
        .masked_fill(~valid, float("inf"))
        .topk(16, dim=-1, largest=False, sorted=True)
        .indices
    )
    index = index.gather(-1, best)
    valid = valid.gather(-1, best)
    dx = dx.gather(-1, best)
    yy = residual[rows, index]
    parts = [window_stats(dx[..., :k], yy[..., :k], valid[..., :k]) for k in (4, 8, 16)]
    raw = torch.stack(
        (
            slog(100 * yy[..., :8]) * valid[..., :8],
            slog(dx[..., :8] / 20) * valid[..., :8],
            valid[..., :8].double(),
        ),
        -1,
    ).flatten(-2)
    supported = torch.cat(parts + [raw], -1).reshape(len(rs), b.units, -1)
    legacy, audit = refresh(rs, actions, physics, device)
    supported = torch.cat((supported, legacy[..., -26:].double()), -1).float()
    if supported.shape[-1] != PROFILE_DIM or not bool(torch.isfinite(supported).all()):
        raise RuntimeError("invalid supported residual features")
    audit.update(
        projection_max_difference_m=max(error, audit["projection_max_difference_m"]),
        coverage_once=True,
        supported_regression_fraction=float(
            torch.cat([v[..., 7].flatten() for v in parts]).mean()
        ),
        anchors_per_unit=15,
    )
    return legacy, supported, audit


@torch.enable_grad()
def coupled(records, actions, physics, device):
    b = bucket([observed(r) for r in records], physics, device)
    action = actions.detach().double().requires_grad_(True)
    e = bg.construct_elements(torch.atanh(action.clamp(-0.95, 0.95)), b)
    residual, _, _ = bg.batched_distances(b, e)
    mse = (residual.square() * b.valid).sum(1) / b.counts
    gradient = torch.autograd.grad(0.5 * mse.sum(), action, retain_graph=True)[
        0
    ].detach()
    probes = []
    for probe in range(PROBES):
        signs = torch.zeros_like(residual)
        for row, r in enumerate(records):
            seed = int(
                hashlib.sha256(
                    f"supported-final-20261018:{r['route_id']}:{probe}".encode()
                ).hexdigest()[:15],
                16,
            )
            rng = torch.Generator(device="cpu").manual_seed(seed)
            z = 2 * torch.randint(0, 2, (len(r["points"]),), generator=rng) - 1
            signs[row, : len(z)] = z.to(device)
        value = (residual * signs * b.valid / b.counts.sqrt()[:, None]).sum()
        probes.append(
            torch.autograd.grad(value, action, retain_graph=probe + 1 < PROBES)[0]
            .detach()
            .flatten(1)
        )
    z = torch.stack(probes, -1)
    normal = z @ z.transpose(1, 2) / PROBES
    sens = normal.diagonal(dim1=-2, dim2=-1).clamp_min(1e-16).sqrt()
    sens = sens.clamp_min(sens.mean(1, keepdim=True) * 1e-4)
    correlation = normal / sens[:, :, None] / sens[:, None, :]
    g = gradient.flatten(1) / sens
    eye = torch.eye(g.shape[1], device=device, dtype=torch.float64)[None]
    scale = (0.01 / sens).clamp_max(0.05)
    directions = []
    for damp in (0.1, 1.0, 10.0):
        delta = (
            torch.linalg.solve(correlation + damp * eye, -g[..., None]).squeeze(-1)
            / sens
        )
        relative = (delta / scale).abs().amax(1, keepdim=True).clamp_min(1.0)
        directions.append((delta / relative).reshape_as(action))
    directions = torch.stack(directions, -2)
    u = action.shape[1]
    blocks = correlation.reshape(len(records), u, 4, u, 4)
    unit = torch.arange(u, device=device)
    # Explicit gather avoids advanced-indexing reordering the batch dimension.
    self_block = torch.stack([blocks[:, i, :, i, :] for i in range(u)], 1)
    left = torch.stack(
        [blocks[:, i, :, max(0, i - 1), :] * (i > 0) for i in range(u)], 1
    )
    right = torch.stack(
        [blocks[:, i, :, min(u - 1, i + 1), :] * (i + 1 < u) for i in range(u)], 1
    )
    grad_feature = slog(
        gradient
        / (mse.detach().sqrt()[:, None, None] * sens.reshape_as(action)).clamp_min(
            1e-14
        )
    )
    relative_sens = torch.log1p(sens / sens.mean(1, keepdim=True)).reshape_as(action)
    features = (
        torch.cat(
            (
                grad_feature,
                relative_sens,
                self_block.flatten(-2),
                left.flatten(-2),
                right.flatten(-2),
                (directions / scale.reshape_as(action)[:, :, None, :]).flatten(-2),
            ),
            -1,
        )
        .float()
        .clamp(-20, 20)
    )
    if features.shape[-1] != PHYSICS_DIM or not bool(torch.isfinite(features).all()):
        raise RuntimeError("invalid coupled geometry sketch")
    return (
        features.detach(),
        directions.detach(),
        scale.reshape_as(action).detach(),
        dict(
            probes=PROBES,
            normal_rank_bound=PROBES,
            gradient_norm=float(gradient.norm()),
            sensitivity_min=float(sens.min()),
            sensitivity_max=float(sens.max()),
        ),
    )
