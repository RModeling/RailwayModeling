"""Single-unit V90 network and trained feature interface."""

from __future__ import annotations

import math
from dataclasses import dataclass

import torch
from torch import nn

from .geometry import GeometryConfig


@dataclass
class V80Config:
    feature_dim: int = 490
    bins: int = 128
    hidden_dim: int = 384
    dropout: float = 0.05
    learning_rate: float = 2.0e-4
    weight_decay: float = 1.0e-5
    steps: int = 1000
    batch_size: int = 512
    validate_every: int = 100
    metric_routes: int = 160
    reference_radius_m: float = 1000.0
    edge_width_m: float = 2.0
    map_weight: float = 1.0
    support_weight: float = 0.25
    action_weight: float = 1.0
    direction_weight: float = 0.10
    geometry_weight: float = 0.0
    geometry_batch_size: int = 16
    radius_sign_weight: float = 0.0
    radius_sign_margin: float = 0.006
    radius_direction_deadband: float = 0.0025
    platform_delta_weight: float = 0.0
    platform_delta_scale: float = 0.01
    platform_direction_weight: float = 0.0
    spiral_radius_weight: float = 0.0
    spiral_radius_weight_min: float = 0.5
    spiral_radius_weight_max: float = 3.0
    normalized_ls_weight: float = 0.0
    normalized_ls_scale: float = 0.02
    ls_delta_floor_m: float = 0.0
    ls_delta_per_radius: float = 1.0e6
    disable_observed_curvature_input: bool = False
    use_core_observed: bool = False
    gate_core_observed: bool = False
    core_confidence_threshold: float = 0.5
    core_delta_deadband: float = 0.02
    core_require_observed_agreement: bool = False
    direction_deadband: float = 0.0025
    height_delta_limit: float = 0.45
    seed: int = 20260880

    @property
    def map_channels(self) -> int:
        return 6 if bool(self.use_core_observed) else 4

    @property
    def input_dim(self) -> int:
        return self.feature_dim + self.map_channels * self.bins


def _make_input(
    data: dict[str, torch.Tensor], config: V80Config | None = None
) -> torch.Tensor:
    init_log_height = data["init_log_height"].float()
    if config is not None and bool(config.disable_observed_curvature_input):
        observed_log_height = init_log_height
    else:
        observed_log_height = data["observed_log_height"].float()
    parts = [
        data["feature"].float(),
        init_log_height,
        data["init_circle"].float(),
        data["init_spiral"].float(),
        observed_log_height,
    ]
    if "core_observed_log_height" in data and "core_observed_confidence" in data:
        core_log_height = data["core_observed_log_height"].float()
        core_confidence = data["core_observed_confidence"].float()
        if config is not None and bool(config.gate_core_observed):
            core_delta = core_log_height - init_log_height
            gate = (core_confidence >= float(config.core_confidence_threshold)) & (
                core_delta.abs() >= float(config.core_delta_deadband)
            )
            if bool(config.core_require_observed_agreement):
                observed_delta = observed_log_height - init_log_height
                agreement = (
                    observed_delta.abs() >= float(config.core_delta_deadband)
                ) & (torch.sign(observed_delta) == torch.sign(core_delta))
                gate = gate & agreement
            gate_f = gate.float()
            core_log_height = torch.where(gate, core_log_height, init_log_height)
            core_confidence = core_confidence * gate_f
        parts.extend(
            [
                core_log_height,
                core_confidence,
            ]
        )
    return torch.cat(tuple(parts), dim=1)


@dataclass
class DirectV80FeatureGeometryConfig:
    feature_dim: int = 490
    bins: int = 128
    map_channels: int = 4
    hidden_dim: int = 384
    dropout: float = 0.05
    learning_rate: float = 2.0e-4
    weight_decay: float = 1.0e-5
    steps: int = 1200
    batch_size: int = 512
    validate_every: int = 100
    metric_routes: int = 160
    full_validate_every: int = 0
    parameter_weight: float = 1.0
    direction_weight: float = 0.10
    geometry_weight: float = 0.25
    geometry_batch_size: int = 16
    huber_beta_standardized: float = 0.25
    direction_deadband: float = 0.0025
    radius_direction_deadband: float = 0.0025
    gradient_clip_norm: float = 5.0
    stratified_radius_sampling: bool = True
    normalized_ls_weight: float = 0.0
    normalized_ls_scale: float = 0.02
    ls_delta_floor_m: float = 0.0
    ls_delta_per_radius: float = 1.0e6
    seed: int = 20260893

    @property
    def input_dim(self) -> int:
        return self.feature_dim + self.map_channels * self.bins


class DirectParameterV80FeatureNet(nn.Module):
    """Same V80 global/map encoder, but direct parameter-action output."""

    def __init__(self, config: DirectV80FeatureGeometryConfig):
        super().__init__()
        self.config = config
        self.register_buffer("feature_mean", torch.zeros(config.input_dim))
        self.register_buffer("feature_scale", torch.ones(config.input_dim))
        self.register_buffer("target_scale", torch.ones(4))
        self.global_trunk = nn.Sequential(
            nn.Linear(config.feature_dim, config.hidden_dim),
            nn.LayerNorm(config.hidden_dim),
            nn.GELU(),
            nn.Dropout(config.dropout),
            nn.Linear(config.hidden_dim, config.hidden_dim),
            nn.LayerNorm(config.hidden_dim),
            nn.GELU(),
            nn.Dropout(config.dropout),
        )
        self.map_encoder = nn.Sequential(
            nn.Conv1d(config.map_channels, 64, kernel_size=7, padding=3),
            nn.GELU(),
            nn.Conv1d(64, 128, kernel_size=7, padding=3),
            nn.GELU(),
            nn.Conv1d(128, 128, kernel_size=5, padding=2),
            nn.GELU(),
        )
        self.map_pool = nn.Sequential(
            nn.Linear(128, config.hidden_dim),
            nn.LayerNorm(config.hidden_dim),
            nn.GELU(),
        )
        self.fuse = nn.Sequential(
            nn.Linear(2 * config.hidden_dim, config.hidden_dim),
            nn.LayerNorm(config.hidden_dim),
            nn.GELU(),
        )
        self.action_head = nn.Linear(config.hidden_dim, 4)
        self.direction_head = nn.Linear(config.hidden_dim, 12)
        nn.init.zeros_(self.action_head.weight)
        nn.init.zeros_(self.action_head.bias)

    def forward(self, x: torch.Tensor) -> dict[str, torch.Tensor]:
        x_norm = (x - self.feature_mean) / self.feature_scale.clamp_min(1.0e-4)
        global_x = x_norm[:, : self.config.feature_dim]
        map_x = x_norm[:, self.config.feature_dim :].reshape(
            x.shape[0], self.config.map_channels, self.config.bins
        )
        global_hidden = self.global_trunk(global_x)
        map_feature = self.map_encoder(map_x)
        map_hidden = self.map_pool(map_feature.mean(dim=-1))
        hidden = self.fuse(torch.cat((global_hidden, map_hidden), dim=-1))
        action = torch.tanh(self.action_head(hidden)).clamp(-0.95, 0.95)
        return {
            "action": action,
            "direction_logits": self.direction_head(hidden).reshape(-1, 4, 3),
        }


def _ls_delta_limit_m(
    init_radius: torch.Tensor,
    config: DirectV80FeatureGeometryConfig,
) -> torch.Tensor:
    floor = init_radius.new_tensor(float(config.ls_delta_floor_m))
    per_radius = init_radius.abs().clamp_min(1.0) * float(config.ls_delta_per_radius)
    return (floor + per_radius).clamp_min(0.0)


def _clamp_action_ls_by_radius(
    action: torch.Tensor,
    init_radius: torch.Tensor,
    init_ls: torch.Tensor,
    geometry: GeometryConfig,
    config: DirectV80FeatureGeometryConfig,
) -> torch.Tensor:
    if (
        float(config.ls_delta_floor_m) <= 0.0
        and float(config.ls_delta_per_radius) >= 1.0e5
    ):
        return action
    init_ls_safe = init_ls.clamp_min(1.0e-6)
    pred_ls = init_ls_safe * torch.exp(
        action[:, 3].clamp(-0.95, 0.95) * float(geometry.max_log_spiral)
    )
    limit = _ls_delta_limit_m(init_radius, config)
    pred_ls = init_ls_safe + (pred_ls - init_ls_safe).clamp(-limit, limit)
    clamped = action.clone()
    clamped[:, 3] = (
        torch.log(pred_ls.clamp_min(1.0e-6) / init_ls_safe)
        / float(geometry.max_log_spiral)
    ).clamp(-0.95, 0.95)
    return clamped


def observed_log_curvature_from_points(
    raw_points: torch.Tensor,
    raw_station_m: torch.Tensor,
    station_m: torch.Tensor,
) -> torch.Tensor:
    """Build the V80 log-curvature profile on a grid relative to the first observation."""
    if (
        raw_station_m.ndim != 1
        or raw_points.shape != (raw_station_m.numel(), 2)
        or station_m.ndim != 1
    ):
        raise ValueError("Expected raw XY points [points, 2] and one-dimensional station arrays.")
    grid = station_m.to(dtype=torch.float64).contiguous()
    points = raw_points.to(device=grid.device, dtype=grid.dtype)
    mileage = raw_station_m.to(device=grid.device, dtype=grid.dtype)
    if mileage.numel() < 5:
        return torch.zeros_like(grid, dtype=torch.float32)
    mileage = mileage - mileage[0]
    valid = torch.diff(mileage) > 1.0e-6
    if valid.sum() < 4:
        return torch.zeros_like(grid, dtype=torch.float32)

    segments = torch.diff(points, dim=0)[valid]
    segment_stations = (0.5 * (mileage[:-1] + mileage[1:]))[valid]
    headings = torch.atan2(segments[:, 1], segments[:, 0])
    turns = torch.diff(headings)
    turns = torch.where(turns > math.pi, turns - math.tau, turns)
    turns = torch.where(turns < -math.pi, turns + math.tau, turns)
    distances = torch.diff(segment_stations)
    valid_turns = distances > 1.0e-6
    if valid_turns.sum() < 3:
        return torch.zeros_like(grid, dtype=torch.float32)
    curvature = turns[valid_turns] / distances[valid_turns]
    if curvature.numel() >= 7:
        curvature = torch.nn.functional.avg_pool1d(
            curvature[None, None], kernel_size=7, stride=1, padding=3
        )[0, 0]

    curvature_stations = (0.5 * (segment_stations[:-1] + segment_stations[1:]))[valid_turns]
    height = (V80Config.reference_radius_m * curvature.abs()).clamp(1.0e-5, 20.0).log()
    right = torch.searchsorted(curvature_stations, grid).clamp(1, height.numel() - 1)
    left = right - 1
    fraction = (grid - curvature_stations[left]) / (
        curvature_stations[right] - curvature_stations[left]
    )
    inside = (grid >= curvature_stations[0]) & (grid <= curvature_stations[-1])
    return torch.where(
        inside, torch.lerp(height[left], height[right], fraction), math.log(1.0e-5)
    ).float()


def build_local_input(
    features: torch.Tensor,
    initial_log_radius: torch.Tensor,
    circular_support: torch.Tensor,
    transition_support: torch.Tensor,
    observed_log_height: torch.Tensor | None = None,
    *,
    disable_observed_curvature_input: bool = False,
) -> torch.Tensor:
    """Pack the four map channels, using measured log-curvature by default."""
    if disable_observed_curvature_input:
        observed_log_height = initial_log_radius
    elif observed_log_height is None or observed_log_height.shape != initial_log_radius.shape:
        raise ValueError("Provide observed_log_height with the same shape as initial_log_radius.")
    return _make_input(
        {
            "feature": features,
            "init_log_height": initial_log_radius,
            "init_circle": circular_support,
            "init_spiral": transition_support,
            "observed_log_height": observed_log_height,
        },
    )
