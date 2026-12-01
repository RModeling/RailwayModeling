"""Check the released checkpoints and forward passes on a synthetic CPU case."""

import math

import torch

from . import (
    build_local_input,
    load_initial_segmentation,
    load_local_refinement,
    load_m70,
    make_route_record,
    observed_log_curvature_from_points,
    predict_route_actions,
)
from .geometry import bucket, construct_elements


def main():
    torch.set_num_threads(1)
    segmenter = load_initial_segmentation()
    axis = torch.linspace(0, 12_000, 1_201)
    window = torch.stack((axis, 40 * torch.sin(axis / 800.0)), dim=-1).unsqueeze(0)
    with torch.no_grad():
        heads = segmenter.predict_heads(window)
    assert (
        heads["segment_logits"].shape == heads["presence_logits"].shape == (1, 1201, 4)
    )
    assert all(
        value is None or bool(torch.isfinite(value).all()) for value in heads.values()
    )

    local, _ = load_local_refinement()
    log_radius = torch.full((1, 128), math.log(1000 / 800))
    circle = torch.zeros(1, 128)
    circle[:, 42:86] = 1
    transition = torch.zeros_like(circle)
    transition[:, 32:42] = 1
    transition[:, 86:96] = 1
    observed_log_height = observed_log_curvature_from_points(
        window[0], axis, torch.linspace(0, 12_000, 128)
    )[None]
    local_features = build_local_input(
        torch.zeros(1, 490), log_radius, circle, transition, observed_log_height
    )
    assert torch.equal(local_features[:, -128:], observed_log_height)
    assert not torch.equal(local_features[:, -128:], log_radius)
    with torch.no_grad():
        output = local(local_features)
    assert output["action"].shape == (1, 4) and torch.isfinite(output["action"]).all()
    assert output["direction_logits"].shape == (1, 4, 3)

    model, physics = load_m70()
    q = {
        "start_point": torch.tensor([0.0, 0.0], dtype=torch.float64),
        "pi_xy": torch.tensor([[1200.0, 0.0]], dtype=torch.float64),
        "end_point": torch.tensor([2200.0, 600.0], dtype=torch.float64),
        "radius_values": torch.tensor([800.0], dtype=torch.float64),
        "spiral_values": torch.tensor([90.0], dtype=torch.float64),
    }
    base = torch.zeros(1, 4)
    seed = dict(unit_count=1, points=torch.zeros(2, 2), station=torch.arange(2), q=q)
    geom = construct_elements(
        base.double()[None], bucket([seed], physics, torch.device("cpu"))
    )
    length = geom["lengths"][0]
    station = torch.cat((length.new_zeros(1), length.cumsum(0)))
    points = torch.cat((geom["starts"][0], geom["ends"][0, -1:]), dim=0)
    points[2, 1] += 0.02
    record = make_route_record(
        "smoke", points, station, q, local_features, base, physics
    )
    actions = predict_route_actions(model, [record], physics)
    assert actions.shape == (1, 1, 4) and torch.isfinite(actions).all()
    print("Initial segmentation, single-unit refinement and M70 passed.")


if __name__ == "__main__":
    main()
