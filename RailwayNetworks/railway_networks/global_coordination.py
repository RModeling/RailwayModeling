"""Hierarchical graph coordination and its M70 refinement passes."""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass
from typing import Any

import torch
from torch import nn
from torch.nn import functional as F

from . import geometry as bg
from . import residual_features as feedback
from .geometry import bucket


@dataclass
class LightGNNConfig:
    input_dim: int = 1002
    aux_dim: int = 4
    hidden_dim: int = 128
    layers: int = 3
    group_pool_size: int = 3
    group_stride: int = 2
    group_layers: int = 2
    group_chain_layers: int = 2
    global_latents: int = 4
    global_heads: int = 4
    global_layers: int = 2
    dropout: float = 0.05
    residual_limit: float = 0.25
    learning_rate: float = 2.0e-4
    weight_decay: float = 1.0e-5
    steps: int = 3000
    batch_routes: int = 48
    validate_every: int = 200
    metric_rows: int = 320
    train_metric_routes: int = 64
    complete_routes_only: bool = False
    stratified_route_sampling: bool = False
    sampling_length_bins: int = 3
    sampling_difficulty_bins: int = 3
    local_action_weight: float = 0.35
    residual_weight: float = 0.02
    smooth_weight: float = 0.02
    hardness_weight: float = 0.05
    group_weight: float = 0.05
    global_weight: float = 0.08
    reconstruction_weight: float = 0.50
    route_rmse_weight: float = 4.0
    reconstruction_boundary_weight: float = 0.20
    local_reconstruction_weight: float = 0.0
    group_reconstruction_weight: float = 0.0
    global_reconstruction_weight: float = 1.0
    physics_local_geometry_weight: float = 0.0
    hardness_temperature: float = 0.5
    huber_beta_standardized: float = 0.25
    gradient_clip_norm: float = 5.0
    seed: int = 20260901


class SetTransformerGlobalPool(nn.Module):
    """Lightweight PMA-style set pooling over unit and group tokens."""

    def __init__(
        self,
        hidden_dim: int,
        num_latents: int,
        num_heads: int,
        layers: int,
        dropout: float,
    ):
        super().__init__()
        self.hidden_dim = int(hidden_dim)
        self.num_latents = max(int(num_latents), 1)
        self.layers = max(int(layers), 1)
        self.seed = nn.Parameter(torch.zeros(1, self.num_latents, self.hidden_dim))
        self.cross_attn = nn.ModuleList()
        self.self_attn = nn.ModuleList()
        self.cross_norm = nn.ModuleList()
        self.self_norm = nn.ModuleList()
        self.ff = nn.ModuleList()
        self.ff_norm = nn.ModuleList()
        self.dropout = nn.Dropout(float(dropout))
        for _ in range(self.layers):
            self.cross_attn.append(
                nn.MultiheadAttention(
                    self.hidden_dim,
                    max(int(num_heads), 1),
                    dropout=float(dropout),
                    batch_first=True,
                )
            )
            self.self_attn.append(
                nn.MultiheadAttention(
                    self.hidden_dim,
                    max(int(num_heads), 1),
                    dropout=float(dropout),
                    batch_first=True,
                )
            )
            self.cross_norm.append(nn.LayerNorm(self.hidden_dim))
            self.self_norm.append(nn.LayerNorm(self.hidden_dim))
            self.ff.append(
                nn.Sequential(
                    nn.Linear(self.hidden_dim, self.hidden_dim * 2),
                    nn.GELU(),
                    nn.Dropout(float(dropout)),
                    nn.Linear(self.hidden_dim * 2, self.hidden_dim),
                )
            )
            self.ff_norm.append(nn.LayerNorm(self.hidden_dim))
        nn.init.normal_(self.seed, mean=0.0, std=0.02)

    def forward(self, tokens: torch.Tensor, mask: torch.Tensor) -> torch.Tensor:
        if tokens.numel() == 0:
            return tokens.new_zeros(tokens.shape[0], self.hidden_dim)
        latents = self.seed.expand(tokens.shape[0], -1, -1)
        padding_mask = ~mask.bool()
        for cross_attn, self_attn, cross_norm, self_norm, ff, ff_norm in zip(
            self.cross_attn,
            self.self_attn,
            self.cross_norm,
            self.self_norm,
            self.ff,
            self.ff_norm,
        ):
            cross_out, _ = cross_attn(
                latents, tokens, tokens, key_padding_mask=padding_mask
            )
            latents = cross_norm(latents + self.dropout(cross_out))
            self_out, _ = self_attn(latents, latents, latents)
            latents = self_norm(latents + self.dropout(self_out))
            latents = ff_norm(latents + self.dropout(ff(latents)))
        return latents.mean(dim=1)


class LocalGroupTransformer(nn.Module):
    """Transformer pooling inside each group, with hardness-aware weighting."""

    def __init__(self, hidden_dim: int, heads: int, layers: int, dropout: float):
        super().__init__()
        self.hidden_dim = int(hidden_dim)
        self.layers = max(int(layers), 1)
        self.dropout = nn.Dropout(float(dropout))
        self.unit_attn = nn.ModuleList()
        self.unit_norm = nn.ModuleList()
        self.unit_ff = nn.ModuleList()
        self.unit_ff_norm = nn.ModuleList()
        self.summary_seed = nn.Parameter(torch.zeros(1, 1, self.hidden_dim))
        self.summary_attn = nn.ModuleList()
        self.summary_norm = nn.ModuleList()
        for _ in range(self.layers):
            self.unit_attn.append(
                nn.MultiheadAttention(
                    self.hidden_dim,
                    max(int(heads), 1),
                    dropout=float(dropout),
                    batch_first=True,
                )
            )
            self.unit_norm.append(nn.LayerNorm(self.hidden_dim))
            self.unit_ff.append(
                nn.Sequential(
                    nn.Linear(self.hidden_dim, self.hidden_dim * 2),
                    nn.GELU(),
                    nn.Dropout(float(dropout)),
                    nn.Linear(self.hidden_dim * 2, self.hidden_dim),
                )
            )
            self.unit_ff_norm.append(nn.LayerNorm(self.hidden_dim))
            self.summary_attn.append(
                nn.MultiheadAttention(
                    self.hidden_dim,
                    max(int(heads), 1),
                    dropout=float(dropout),
                    batch_first=True,
                )
            )
            self.summary_norm.append(nn.LayerNorm(self.hidden_dim))
        nn.init.normal_(self.summary_seed, mean=0.0, std=0.02)

    def forward(
        self,
        tokens: torch.Tensor,
        mask: torch.Tensor,
        importance_logits: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor]:
        if tokens.numel() == 0:
            summary = tokens.new_zeros(tokens.shape[0], self.hidden_dim)
            return summary, tokens
        x = tokens * mask.unsqueeze(-1).to(dtype=tokens.dtype)
        if importance_logits is not None:
            score = importance_logits.masked_fill(~mask, -1.0e4)
            score = torch.softmax(score, dim=1)
            x = x * (1.0 + score.unsqueeze(-1))
        for attn, norm, ff, ff_norm in zip(
            self.unit_attn,
            self.unit_norm,
            self.unit_ff,
            self.unit_ff_norm,
        ):
            attn_out, _ = attn(x, x, x, key_padding_mask=~mask)
            x = norm(x + self.dropout(attn_out))
            x = ff_norm(x + self.dropout(ff(x)))
        summary = self.summary_seed.expand(x.shape[0], -1, -1)
        for attn, norm in zip(self.summary_attn, self.summary_norm):
            summary_out, _ = attn(summary, x, x, key_padding_mask=~mask)
            summary = norm(summary + self.dropout(summary_out))
        return summary.squeeze(1), x


class LightGNNActionCoordinator(nn.Module):
    """Small chain GNN that refines a frozen local action predictor."""

    def __init__(self, config: LightGNNConfig):
        super().__init__()
        self.config = config
        self.register_buffer("feature_mean", torch.zeros(config.input_dim))
        self.register_buffer("feature_scale", torch.ones(config.input_dim))
        self.register_buffer("aux_mean", torch.zeros(config.aux_dim))
        self.register_buffer("aux_scale", torch.ones(config.aux_dim))
        self.register_buffer("action_scale", torch.ones(4))
        node_dim = config.input_dim + config.aux_dim + 4
        self.node_encoder = nn.Sequential(
            nn.Linear(node_dim, config.hidden_dim),
            nn.LayerNorm(config.hidden_dim),
            nn.GELU(),
            nn.Dropout(config.dropout),
            nn.Linear(config.hidden_dim, config.hidden_dim),
            nn.LayerNorm(config.hidden_dim),
            nn.GELU(),
        )
        self.self_layers = nn.ModuleList()
        self.left_layers = nn.ModuleList()
        self.right_layers = nn.ModuleList()
        self.group_message_layers = nn.ModuleList()
        self.group_chain_self_layers = nn.ModuleList()
        self.group_chain_left_layers = nn.ModuleList()
        self.group_chain_right_layers = nn.ModuleList()
        self.group_chain_norms = nn.ModuleList()
        self.global_layers = nn.ModuleList()
        self.norms = nn.ModuleList()
        for _ in range(int(config.layers)):
            self.self_layers.append(nn.Linear(config.hidden_dim, config.hidden_dim))
            self.left_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim, bias=False)
            )
            self.right_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim, bias=False)
            )
            self.group_message_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim, bias=False)
            )
            self.global_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim, bias=False)
            )
            self.norms.append(nn.LayerNorm(config.hidden_dim))
        for _ in range(max(int(config.group_chain_layers), 1)):
            self.group_chain_self_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim)
            )
            self.group_chain_left_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim, bias=False)
            )
            self.group_chain_right_layers.append(
                nn.Linear(config.hidden_dim, config.hidden_dim, bias=False)
            )
            self.group_chain_norms.append(nn.LayerNorm(config.hidden_dim))
        self.unit_importance_head = nn.Linear(config.hidden_dim, 1)
        self.group_transformer = LocalGroupTransformer(
            config.hidden_dim,
            max(int(config.global_heads), 1),
            max(int(config.group_layers), 1),
            config.dropout,
        )
        self.global_pool = SetTransformerGlobalPool(
            config.hidden_dim,
            config.global_latents,
            config.global_heads,
            config.global_layers,
            config.dropout,
        )
        self.out_head = nn.Sequential(
            nn.Linear(config.hidden_dim, config.hidden_dim // 2),
            nn.GELU(),
            nn.Linear(config.hidden_dim // 2, 4),
        )
        self.group_out_head = nn.Sequential(
            nn.Linear(config.hidden_dim, config.hidden_dim // 2),
            nn.GELU(),
            nn.Linear(config.hidden_dim // 2, 4),
        )
        self.global_out_head = nn.Sequential(
            nn.Linear(
                config.hidden_dim * 2 + config.aux_dim + 5, config.hidden_dim // 2
            ),
            nn.GELU(),
            nn.Linear(config.hidden_dim // 2, 4),
        )
        last = self.out_head[-1]
        if isinstance(last, nn.Linear):
            nn.init.zeros_(last.weight)
            nn.init.zeros_(last.bias)
        for head in (self.group_out_head, self.global_out_head):
            tail = head[-1]
            if isinstance(tail, nn.Linear):
                nn.init.zeros_(tail.weight)
                nn.init.zeros_(tail.bias)

    def _group_context(
        self,
        hidden: torch.Tensor,
        mask: torch.Tensor,
        importance_logits: torch.Tensor | None,
        edge_mask: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        batch, length, hidden_dim = hidden.shape
        window_size = max(int(self.config.group_pool_size), 1)
        stride = max(int(self.config.group_stride), 1)
        valid_lengths = [int(mask[row].sum().item()) for row in range(batch)]
        max_groups = max(
            [max(1, (valid_len + stride - 1) // stride) for valid_len in valid_lengths]
            or [1]
        )
        group_context = hidden.new_zeros(batch, length, hidden_dim)
        group_context_counts = hidden.new_zeros(batch, length, 1)
        group_tokens = hidden.new_zeros(batch, max_groups, hidden_dim)
        group_mask = mask.new_zeros(batch, max_groups)
        for row, valid_len in enumerate(valid_lengths):
            if valid_len <= 0:
                continue
            for start in range(0, valid_len, stride):
                group_index = start // stride
                end = min(start + window_size, valid_len)
                if end <= start:
                    continue
                if (
                    edge_mask is not None
                    and end - start > 1
                    and not bool(edge_mask[row, start : end - 1].all())
                ):
                    continue
                token_slice = hidden[row : row + 1, start:end]
                mask_slice = mask[row : row + 1, start:end]
                importance_slice = None
                if importance_logits is not None:
                    importance_slice = importance_logits[row : row + 1, start:end]
                summary, enhanced = self.group_transformer(
                    token_slice,
                    mask_slice,
                    importance_slice,
                )
                group_context[row, start:end] += enhanced[0, : end - start]
                group_context_counts[row, start:end] += 1.0
                group_tokens[row, group_index] = summary[0]
                group_mask[row, group_index] = True
        group_context = group_context / group_context_counts.clamp_min(1.0)
        return group_context, group_tokens, group_mask

    def _broadcast_group_tokens(
        self,
        group_tokens: torch.Tensor,
        unit_mask: torch.Tensor,
        edge_mask: torch.Tensor | None = None,
    ) -> torch.Tensor:
        batch, groups, hidden_dim = group_tokens.shape
        length = unit_mask.shape[1]
        if groups <= 0 or length <= 0:
            return group_tokens.new_zeros(batch, length, hidden_dim)
        window_size = max(int(self.config.group_pool_size), 1)
        stride = max(int(self.config.group_stride), 1)
        broadcast = group_tokens.new_zeros(batch, length, hidden_dim)
        counts = group_tokens.new_zeros(batch, length, 1)
        for row in range(batch):
            valid_len = int(unit_mask[row].sum().item())
            if valid_len <= 0:
                continue
            group_count = min(groups, max(1, (valid_len + stride - 1) // stride))
            for group_index in range(group_count):
                start = group_index * stride
                end = min(start + window_size, valid_len)
                if end <= start:
                    continue
                if (
                    edge_mask is not None
                    and end - start > 1
                    and not bool(edge_mask[row, start : end - 1].all())
                ):
                    continue
                broadcast[row, start:end] += group_tokens[row, group_index]
                counts[row, start:end] += 1.0
        broadcast = broadcast / counts.clamp_min(1.0)
        return broadcast * unit_mask.unsqueeze(-1).to(dtype=broadcast.dtype)

    def forward(
        self,
        x: torch.Tensor,
        aux: torch.Tensor,
        base_action: torch.Tensor,
        mask: torch.Tensor,
        edge_mask: torch.Tensor | None = None,
    ) -> dict[str, torch.Tensor]:
        x_norm = (x - self.feature_mean) / self.feature_scale.clamp_min(1.0e-4)
        aux_norm = (aux - self.aux_mean) / self.aux_scale.clamp_min(1.0e-4)
        node = torch.cat((x_norm, aux_norm, base_action), dim=-1)
        mask_f = mask.unsqueeze(-1).to(dtype=node.dtype)
        hidden = self.node_encoder(node) * mask_f
        importance_logits = self.unit_importance_head(hidden).squeeze(-1)
        group_tokens = hidden.new_zeros(hidden.shape[0], 1, hidden.shape[-1])
        group_mask = mask.new_zeros(hidden.shape[0], 1)
        global_hidden = hidden.new_zeros(hidden.shape[0], hidden.shape[-1])
        for self_layer, left_layer, right_layer, group_layer, global_layer, norm in zip(
            self.self_layers,
            self.left_layers,
            self.right_layers,
            self.group_message_layers,
            self.global_layers,
            self.norms,
        ):
            group_context, group_tokens, group_mask = self._group_context(
                hidden,
                mask,
                importance_logits,
                edge_mask,
            )
            group_mask_f = group_mask.unsqueeze(-1).to(dtype=group_tokens.dtype)
            refined_group = group_tokens
            for chain_self, chain_left, chain_right, chain_norm in zip(
                self.group_chain_self_layers,
                self.group_chain_left_layers,
                self.group_chain_right_layers,
                self.group_chain_norms,
            ):
                group_left = torch.zeros_like(refined_group)
                group_right = torch.zeros_like(refined_group)
                group_left[:, 1:] = refined_group[:, :-1]
                group_right[:, :-1] = refined_group[:, 1:]
                group_update = (
                    chain_self(refined_group)
                    + chain_left(group_left)
                    + chain_right(group_right)
                )
                refined_group = F.gelu(chain_norm(group_update)) * group_mask_f
            group_broadcast = self._broadcast_group_tokens(
                refined_group, mask, edge_mask
            )
            global_tokens = torch.cat((hidden, refined_group), dim=1)
            global_mask = torch.cat((mask, group_mask), dim=1)
            global_hidden = self.global_pool(global_tokens, global_mask)
            left = torch.zeros_like(hidden)
            right = torch.zeros_like(hidden)
            left[:, 1:] = hidden[:, :-1]
            right[:, :-1] = hidden[:, 1:]
            if edge_mask is not None:
                edge_mask_f = edge_mask.unsqueeze(-1).to(dtype=hidden.dtype)
                left[:, 1:] = left[:, 1:] * edge_mask_f
                right[:, :-1] = right[:, :-1] * edge_mask_f
            update = (
                self_layer(hidden)
                + left_layer(left)
                + right_layer(right)
                + group_layer(group_context + group_broadcast)
                + global_layer(global_hidden).unsqueeze(1)
            )
            hidden = F.gelu(norm(update)) * mask_f
            importance_logits = self.unit_importance_head(hidden).squeeze(-1)
        unit_action = torch.tanh(self.out_head(hidden)) * float(
            self.config.residual_limit
        )
        unit_action = unit_action * mask_f
        group_action = torch.tanh(self.group_out_head(refined_group)) * float(
            self.config.residual_limit
        )
        group_action = group_action * group_mask.unsqueeze(-1).to(
            dtype=group_action.dtype
        )
        valid_lengths = mask.sum(dim=1).clamp_min(1)
        route_position = torch.arange(
            mask.shape[1], device=mask.device, dtype=hidden.dtype
        ).unsqueeze(0)
        route_position = route_position / (valid_lengths - 1).clamp_min(1).unsqueeze(1)
        route_position = 2.0 * route_position - 1.0
        route_position = torch.where(
            (valid_lengths > 1).unsqueeze(1),
            route_position,
            torch.zeros_like(route_position),
        )
        global_features = torch.cat(
            (
                global_hidden.unsqueeze(1).expand(-1, mask.shape[1], -1),
                hidden,
                base_action,
                aux_norm,
                route_position.unsqueeze(-1),
            ),
            dim=-1,
        )
        global_action = torch.tanh(self.global_out_head(global_features)) * float(
            self.config.residual_limit
        )
        global_action = global_action * mask_f
        # C is the frozen local optimizer. The coordinator decomposes its
        # residual into unit-specific, contiguous 3-unit, and route-wide terms.
        group_action_broadcast = self._broadcast_group_tokens(
            group_action, mask, edge_mask
        )
        global_action_broadcast = global_action
        action = (
            base_action + unit_action + group_action_broadcast + global_action_broadcast
        ).clamp(-0.95, 0.95) * mask_f
        residual = action - base_action
        return {
            "action": action,
            "unit_action": unit_action,
            "residual": residual * mask_f,
            "importance_logits": importance_logits
            * mask.to(dtype=importance_logits.dtype),
            "group_action": group_action,
            "group_mask": group_mask,
            "global_action": global_action,
        }


def build_aux(rows: list[dict[str, Any]]) -> torch.Tensor:
    values = torch.zeros(len(rows), 4, dtype=torch.float32)
    for index, row in enumerate(rows):
        route_unit_count = float(
            row.get("route_unit_count") or row.get("unit_count") or 1.0
        )
        route_unit_count = max(route_unit_count, 1.0)
        predicted_index = float(row.get("predicted_unit_index") or 1.0)
        route_total_m = float(row.get("route_total_m") or 0.0)
        if route_total_m <= 0.0 and "raw_mile" in row:
            mile = row["raw_mile"]
            route_total_m = float((mile[-1] - mile[0]).detach().cpu())
        pos = predicted_index / route_unit_count
        values[index] = torch.tensor(
            [
                pos,
                2.0 * pos - 1.0,
                min(route_unit_count / 30.0, 2.0),
                math.log1p(max(route_total_m, 0.0)) / 12.0,
            ],
            dtype=torch.float32,
        )
    return values


HEADS = ("out_head", "group_out_head", "global_out_head")


class TwoRound(torch.nn.Module):
    def __init__(self, payload):
        super().__init__()
        cfg = dict(payload["config"])
        cfg["dropout"] = 0.0
        self.config = LightGNNConfig(**cfg)
        self.first = LightGNNActionCoordinator(self.config)
        self.first.load_state_dict(payload["model_state_dict"], strict=True)
        self.correction_heads = torch.nn.ModuleDict(
            {k: copy.deepcopy(getattr(self.first, k)) for k in HEADS}
        )
        for head in self.correction_heads.values():
            torch.nn.init.zeros_(head[-1].weight)
            torch.nn.init.zeros_(head[-1].bias)

    def predict(self, records, physics, device, arm):
        x, aux, base = [
            torch.stack([r[k] for r in records]).to(device)
            for k in ("x", "aux", "base")
        ]
        mask = torch.ones(x.shape[:2], device=device, dtype=torch.bool)
        edge = mask[:, 1:]
        a1 = self.first(x, aux, base, mask, edge)["action"]
        if arm == "single":
            return a1, a1, None
        features, audit = feedback.refresh(records, a1, physics, device)
        x2 = torch.cat((x[..., :1002], features), -1)
        override = {
            f"{name}.{key}": value
            for name, head in self.correction_heads.items()
            for key, value in head.named_parameters()
        }
        out = torch.func.functional_call(
            self.first, override, (x2, aux, a1, mask, edge), strict=False
        )
        low = torch.maximum(base - 0.75, torch.full_like(base, -0.95))
        high = torch.minimum(base + 0.75, torch.full_like(base, 0.95))
        a2 = torch.maximum(low, torch.minimum(high, out["action"]))
        return a2, a1, audit


GATE_INPUT = 506 + 4 + 4 + 10


def signed_log_cm(x):
    return x.sign() * torch.log1p(100.0 * x.abs())


@torch.no_grad()
def geometric_features(records, first, candidate, physics, device):
    b = bucket([feedback.observed(r) for r in records], physics, device)
    e1, e2 = [
        bg.construct_elements(torch.atanh(a.detach().double().clamp(-0.95, 0.95)), b)
        for a in (first, candidate)
    ]
    fractions = torch.linspace(0.0, 1.0, 9, device=device, dtype=torch.float64)[
        None, None, :
    ]

    def markers(e):
        points = (
            e["starts"][:, :, None]
            + fractions[..., None] * (e["ends"] - e["starts"])[:, :, None]
        )
        for kind in (1, 3):
            slots = slice(kind, None, 4)
            station = fractions * e["lengths"][:, slots, None]
            if kind == 3:
                station = e["lengths"][:, slots, None] - station
            anchor = e["starts"][:, slots] if kind == 1 else e["ends"][:, slots]
            points[:, slots] = bg.spiral_point(
                anchor[:, :, None],
                e["dirs"][:, slots, None],
                e["aa"][:, slots, None],
                station,
                e["signs"][:, slots, None],
            )
        slots = slice(2, None, 4)
        radial = e["starts"][:, slots] - e["centers"][:, slots]
        theta = torch.atan2(radial[..., 1], radial[..., 0])[:, :, None]
        sign = torch.where(e["ccw"][:, slots], 1.0, -1.0)[:, :, None]
        theta = theta + sign * fractions * e["lengths"][:, slots, None] / e["radii"][
            :, slots, None
        ].abs().clamp_min(1e-12)
        points[:, slots] = e["centers"][:, slots, None] + e["radii"][
            :, slots, None, None
        ].abs() * torch.stack((theta.cos(), theta.sin()), -1)
        return points

    p1, p2 = markers(e1), markers(e2)
    tangent = bg.normalize(
        torch.cat(
            (
                p1[:, :, 1:2] - p1[:, :, :1],
                p1[:, :, 2:] - p1[:, :, :-2],
                p1[:, :, -1:] - p1[:, :, -2:-1],
            ),
            2,
        )
    )
    lateral = bg.cross(p2 - p1, tangent)
    support = (
        4 * torch.arange(b.units, device=device)[:, None]
        + torch.arange(5, device=device)[None]
    )
    sampled = lateral[:, support]
    rms = sampled.square().mean((-1, -2)).sqrt()
    maximum = sampled.abs().amax((-1, -2))
    boundary = (e2["ends"] - e1["ends"]).norm(dim=-1)[:, support[:, :4]].amax(-1)
    delta = candidate.detach().double() - first.detach().double()
    mileage = ((e2["lengths"].sum(1) - b.mileage_span) / b.mileage_tolerance)[
        :, None
    ].expand(-1, b.units)
    result = (
        torch.stack(
            (
                torch.log1p(100.0 * rms),
                torch.log1p(100.0 * maximum),
                torch.log1p(
                    100.0
                    * (e2["centers"][:, 2::4] - e1["centers"][:, 2::4]).norm(dim=-1)
                ),
                signed_log_cm(e2["radii"][:, 2::4] - e1["radii"][:, 2::4]),
                signed_log_cm(e2["lengths"][:, 1::4] - e1["lengths"][:, 1::4]),
                signed_log_cm(e2["lengths"][:, :-1:4] - e1["lengths"][:, :-1:4]),
                signed_log_cm(e2["lengths"][:, 4::4] - e1["lengths"][:, 4::4]),
                torch.log1p(100.0 * boundary),
                mileage,
                torch.log1p(rms / delta.norm(dim=-1).clamp_min(1e-6)),
            ),
            -1,
        )
        .float()
        .clamp(-20.0, 20.0)
    )
    if result.shape != (*first.shape[:2], 10) or not bool(torch.isfinite(result).all()):
        raise RuntimeError("invalid geometric step descriptor")
    return result


class GeometryDampedTwoRound(TwoRound):
    def __init__(self, payload, adaptive):
        super().__init__(payload)
        self.adaptive = adaptive
        self.step_gate = torch.nn.Sequential(
            torch.nn.Linear(GATE_INPUT, 64),
            torch.nn.GELU(),
            torch.nn.Linear(64, 32),
            torch.nn.GELU(),
            torch.nn.Linear(32, 4),
        )
        torch.nn.init.zeros_(self.step_gate[-1].weight)
        torch.nn.init.zeros_(self.step_gate[-1].bias)
        self.gate_summary = {}
        self.gate_evaluation = []

    def predict(self, records, physics, device, arm):
        if not self.adaptive:
            return super().predict(records, physics, device, arm)
        x, aux, base = [
            torch.stack([r[k] for r in records]).to(device)
            for k in ("x", "aux", "base")
        ]
        mask = torch.ones(x.shape[:2], device=device, dtype=torch.bool)
        edge = mask[:, 1:]
        first = self.first(x, aux, base, mask, edge)["action"]
        if arm == "single":
            return first, first, None
        features, audit = feedback.refresh(records, first, physics, device)
        x2 = torch.cat((x[..., :1002], features), -1)
        override = {
            f"{name}.{key}": v
            for name, head in self.correction_heads.items()
            for key, v in head.named_parameters()
        }
        proposed = torch.func.functional_call(
            self.first, override, (x2, aux, first, mask, edge), strict=False
        )["action"]
        low = torch.maximum(base - 0.75, torch.full_like(base, -0.95))
        high = torch.minimum(base + 0.75, torch.full_like(base, 0.95))
        candidate = torch.maximum(low, torch.minimum(high, proposed))
        correction = candidate - first
        response = geometric_features(records, first, candidate, physics, device)
        normalized = (
            (features - self.first.feature_mean[1002:])
            / self.first.feature_scale[1002:].clamp_min(1e-4)
        ).clamp(-20.0, 20.0)
        gate_input = torch.cat(
            (
                normalized,
                first.detach(),
                (correction.detach() / self.first.action_scale.clamp_min(1e-4)).clamp(
                    -20.0, 20.0
                ),
                response,
            ),
            -1,
        ).detach()
        multiplier = 2.0 * torch.sigmoid(self.step_gate(gate_input))
        # Algebraically first+multiplier*correction; this form reproduces the source
        # candidate bit-for-bit at multiplier1 without subtract/add roundoff.
        result = torch.maximum(
            low, torch.minimum(high, candidate + (multiplier - 1.0) * correction)
        )
        m = multiplier.detach()
        self.gate_summary = dict(
            step_multiplier_mean=float(m.mean()),
            step_multiplier_min=float(m.min()),
            step_multiplier_max=float(m.max()),
            step_multiplier_below_half_fraction=float((m < 0.5).float().mean()),
        )
        if not self.training:
            self.gate_evaluation.append(
                dict(
                    count=m.numel(),
                    sum=float(m.sum()),
                    below_half=int((m < 0.5).sum()),
                    per_parameter_sum=m.sum((0, 1)).cpu().tolist(),
                    minimum=float(m.min()),
                    maximum=float(m.max()),
                )
            )
        return result, first, audit


class NewDirection(torch.nn.Module):
    def __init__(self, dim):
        super().__init__()
        self.encoder = torch.nn.Sequential(
            torch.nn.Linear(dim, 128),
            torch.nn.GELU(),
            torch.nn.Linear(128, 128),
            torch.nn.GELU(),
        )
        self.messages = torch.nn.ModuleList(
            [
                torch.nn.Sequential(
                    torch.nn.Linear(512, 128),
                    torch.nn.GELU(),
                    torch.nn.Linear(128, 128),
                )
                for _ in range(2)
            ]
        )
        self.norms = torch.nn.ModuleList([torch.nn.LayerNorm(128) for _ in range(2)])
        self.output = torch.nn.Linear(128, 16)
        torch.nn.init.zeros_(self.output.weight)
        torch.nn.init.zeros_(self.output.bias)

    def forward(self, x):
        h = self.encoder(x)
        for message, norm in zip(self.messages, self.norms):
            zero = torch.zeros_like(h[:, :1])
            left = torch.cat((zero, h[:, :-1]), 1)
            right = torch.cat((h[:, 1:], zero), 1)
            h = norm(
                h
                + message(
                    torch.cat(
                        (h, left, right, h.mean(1, keepdim=True).expand_as(h)), -1
                    )
                )
            )
        return self.output(h)


class M70(torch.nn.Module):
    def __init__(self, source, arm):
        super().__init__()
        self.source = source
        self.arm = arm
        self.config = source.config
        self.cache = {}
        self.source_cache = {}
        self.direction = NewDirection(feedback.PROFILE_DIM + feedback.PHYSICS_DIM + 4)
        for parameter in self.source.parameters():
            parameter.requires_grad_(False)

    def source_actions(self, records, physics, device):
        missing = [r for r in records if r["route_id"] not in self.source_cache]
        if missing:
            self.source.eval()
            with torch.no_grad():
                a = self.source.predict(missing, physics, device, "two")[0]
            for i, r in enumerate(missing):
                self.source_cache[r["route_id"]] = a[i].detach().cpu()
        return torch.stack([self.source_cache[r["route_id"]] for r in records]).to(
            device
        )

    def predict(self, records, physics, device, arm="two"):
        action = self.source_actions(records, physics, device)
        if arm == "single":
            return action, action, None
        missing = [i for i, r in enumerate(records) if r["route_id"] not in self.cache]
        if missing:
            rs = [records[i] for i in missing]
            aa = action[missing]
            legacy, supported, audit = feedback.profiles(rs, aa, physics, device)
            physical, directions, scale, pa = feedback.coupled(rs, aa, physics, device)
            mean = self.source.first.feature_mean[1002:]
            std = self.source.first.feature_scale[1002:].clamp_min(1e-4)
            old = ((legacy - mean) / std).clamp(-20, 20)
            supported[..., -26:] = old[..., -26:]
            residual = (
                F.pad(old, (0, feedback.PROFILE_DIM - old.shape[-1]))
                if self.arm == "legacy"
                else supported.clamp(-20, 20)
            )
            feature = torch.cat((residual, physical, aa.float()), -1).detach()
            for i, r in enumerate(rs):
                self.cache[r["route_id"]] = dict(
                    feature=feature[i].cpu(),
                    directions=directions[i].cpu(),
                    scale=scale[i].cpu(),
                    action=aa[i].cpu(),
                    fit_cm=float(audit["fit_cm"][i]),
                    projection_error=audit["projection_max_difference_m"],
                    support=audit["supported_regression_fraction"],
                )
        entries = [self.cache[r["route_id"]] for r in records]
        cached = torch.stack([v["action"] for v in entries]).to(device)
        if not torch.equal(action, cached):
            raise RuntimeError("immutable FINAL source changed; feature cache invalid")
        x = torch.stack([v["feature"] for v in entries]).to(device)
        directions = torch.stack([v["directions"] for v in entries]).to(device)
        scale = torch.stack([v["scale"] for v in entries]).to(device)
        out = self.direction(x).double()
        direct = out[..., :4].tanh() * scale
        weights = out[..., 4:].reshape(*out.shape[:2], 3, 4).tanh()
        delta = direct + (weights * directions).sum(-2)
        delta = 2 * scale * torch.tanh(delta / (2 * scale).clamp_min(1e-20))
        base = torch.stack([r["base"] for r in records]).to(device).double()
        low = torch.maximum(base - 0.75, torch.full_like(base, -0.95))
        high = torch.minimum(base + 0.75, torch.full_like(base, 0.95))
        final = torch.maximum(low, torch.minimum(high, action.double() + delta))
        audit = dict(
            fit_cm=action.new_tensor([v["fit_cm"] for v in entries]),
            points=sum(len(r["points"]) for r in records),
            coverage_once=True,
            projection_max_difference_m=max(v["projection_error"] for v in entries),
            support_fraction=sum(v["support"] for v in entries) / len(entries),
        )
        return final, action, audit


def make_route_record(
    route_id, points, station, geometry, local_features, local_actions, physics
):
    """Prepare a route from original observations and guarded local actions."""
    units = local_features.shape[0]
    if local_features.shape != (units, 1002) or local_actions.shape != (units, 4):
        raise ValueError("Expected [units, 1002] features and [units, 4] actions.")
    if not 1 <= units <= 70:
        raise ValueError("Expected a route with 1–70 units.")
    if station.ndim != 1 or points.shape != (len(station), 2) or len(station) < 2:
        raise ValueError("Expected an XY array and one station per observation.")
    if not bool(torch.all(station[1:] >= station[:-1])):
        raise ValueError("Observation stations must be nondecreasing.")
    device = local_features.device
    record = {
        "route_id": str(route_id),
        "split": "inference",
        "unit_count": units,
        "points": points.to(dtype=torch.float64),
        "station": (station - station[0]).to(dtype=torch.float64),
        "q": {key: value.to(dtype=torch.float64) for key, value in geometry.items()},
        "base": local_actions.to(dtype=torch.float32),
    }
    span = float(record["station"][-1])
    record["aux"] = build_aux(
        [
            {
                "route_unit_count": units,
                "predicted_unit_index": i + 1,
                "route_total_m": span,
            }
            for i in range(units)
        ]
    )
    # The production M70 checkpoint uses the extended unsaturated unit count.
    record["aux"][:, 2] = units / 30.0
    residual, _ = feedback.refresh(
        [record], record["base"].unsqueeze(0), physics, device
    )
    record["x"] = torch.cat((local_features.float(), residual[0]), dim=-1)
    return record


@torch.no_grad()
def predict_route_actions(model, records, physics):
    """Run one equal-unit-count batch without reusing another batch's caches."""
    if not records or len({r["route_id"] for r in records}) != len(records):
        raise ValueError("Supply a nonempty batch with distinct route IDs.")
    if len({r["unit_count"] for r in records}) != 1:
        raise ValueError("Group routes with the same number of units before inference.")
    model.cache.clear()
    model.source_cache.clear()
    model.source.gate_evaluation.clear()
    try:
        device = next(model.parameters()).device
        final, _, _ = model.predict(records, physics, device)
        return final
    finally:
        model.cache.clear()
        model.source_cache.clear()
        model.source.gate_evaluation.clear()
