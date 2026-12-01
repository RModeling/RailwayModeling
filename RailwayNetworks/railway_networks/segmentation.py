"""Initial segmentation with the CM3 multiscale profile encoder."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import torch
from torch import nn
from torch.nn import functional as F


def wrap_angle(angle):
    return torch.atan2(torch.sin(angle), torch.cos(angle))


PROFILE_FEATURE_DIM = 18


MULTI_SEGMENT_NAMES = ["line", "entry_spiral", "circle", "exit_spiral"]


def cross2(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def normalize2(v, eps=1e-8):
    return v / v.norm(dim=-1, keepdim=True).clamp_min(eps)


def polyline_scale(points):
    lengths = (points[:, 1:] - points[:, :-1]).norm(dim=-1).sum(dim=1, keepdim=True)
    chord = (points[:, -1] - points[:, 0]).norm(dim=-1, keepdim=True)
    return torch.maximum(lengths, chord).clamp_min(0.2)


def point_profile_features(points):
    batch, num_points, _ = points.shape
    device = points.device
    dtype = points.dtype
    scale = polyline_scale(points)
    origin = points[:, 0:1]
    points_rel = (points - origin) / scale[:, None, :]

    first_diff = torch.zeros_like(points)
    first_diff[:, 1:] = points[:, 1:] - points[:, :-1]
    first_diff = first_diff / scale[:, None, :]

    second_diff = torch.zeros_like(points)
    second_diff[:, 1:-1] = points[:, 2:] - 2.0 * points[:, 1:-1] + points[:, :-2]
    second_diff = second_diff / scale[:, None, :]

    seg_vec = points[:, 1:] - points[:, :-1]
    seg_len = seg_vec.norm(dim=-1).clamp_min(1e-6)
    mean_step = (scale / max(num_points - 1, 1)).clamp_min(1e-6)
    step_profile = torch.zeros(batch, num_points, 1, device=device, dtype=dtype)
    if num_points > 1:
        step_profile[:, 0, 0] = seg_len[:, 0] / mean_step.squeeze(-1)
        step_profile[:, -1, 0] = seg_len[:, -1] / mean_step.squeeze(-1)
    if num_points > 2:
        step_profile[:, 1:-1, 0] = 0.5 * (seg_len[:, 1:] + seg_len[:, :-1]) / mean_step

    tangent = torch.zeros_like(points)
    if num_points > 1:
        tangent[:, 0] = seg_vec[:, 0]
        tangent[:, -1] = seg_vec[:, -1]
    if num_points > 2:
        tangent[:, 1:-1] = points[:, 2:] - points[:, :-2]
    tangent = normalize2(tangent)

    seg_heading = (
        torch.atan2(seg_vec[..., 1], seg_vec[..., 0])
        if num_points > 1
        else torch.zeros(batch, 0, device=device, dtype=dtype)
    )
    delta_theta = torch.zeros(batch, num_points, 1, device=device, dtype=dtype)
    curvature = torch.zeros_like(delta_theta)
    if num_points > 2:
        heading_delta = wrap_angle(seg_heading[:, 1:] - seg_heading[:, :-1])
        local_ds = (0.5 * (seg_len[:, 1:] + seg_len[:, :-1]) / scale).clamp_min(1e-4)
        delta_theta[:, 1:-1, 0] = heading_delta
        curvature[:, 1:-1, 0] = torch.tanh((heading_delta / local_ds) / 8.0)

    curvature_diff = torch.zeros_like(curvature)
    curvature_diff[:, 1:] = curvature[:, 1:] - curvature[:, :-1]
    curvature_second = torch.zeros_like(curvature)
    if num_points > 2:
        curvature_second[:, 1:-1] = (
            curvature[:, 2:] - 2.0 * curvature[:, 1:-1] + curvature[:, :-2]
        )

    chord = normalize2(points[:, -1:] - points[:, 0:1])
    rel = points - origin
    chord_residual = (
        cross2(rel, chord.expand_as(points)).unsqueeze(-1) / scale[:, None, :]
    )
    chord_dot = (tangent * chord.expand_as(tangent)).sum(dim=-1, keepdim=True)
    chord_cross = cross2(tangent, chord.expand_as(tangent)).unsqueeze(-1)

    mileage = torch.linspace(0.0, 1.0, num_points, device=device, dtype=dtype)[
        None, :, None
    ].expand(batch, -1, -1)
    return torch.cat(
        [
            points_rel,
            first_diff,
            second_diff,
            tangent,
            mileage,
            step_profile.clamp(0.0, 3.0),
            delta_theta,
            curvature,
            curvature_diff,
            curvature_second,
            curvature.abs(),
            chord_residual,
            chord_dot,
            chord_cross,
        ],
        dim=-1,
    )


class TemporalDifferenceConv1d(nn.Conv1d):
    """DeepPro-style difference convolution along the mileage/profile axis."""

    def forward(self, input):
        diff_weight = self.weight.clone()
        k = diff_weight.shape[-1]
        for idx in range(k):
            left = max(idx - 1, 0)
            right = min(idx + 1, k - 1)
            diff_weight[:, :, idx] = (
                2.0 * self.weight[:, :, idx]
                - self.weight[:, :, left]
                - self.weight[:, :, right]
            )
        return F.conv1d(
            input,
            diff_weight,
            self.bias,
            self.stride,
            self.padding,
            self.dilation,
            self.groups,
        )


class DeepProfileBlock(nn.Module):
    """Residual 1D block for railway mileage profiles."""

    def __init__(self, in_channels, out_channels, dilation=1, use_difference=True):
        super().__init__()
        padding = dilation
        conv_cls = TemporalDifferenceConv1d if use_difference else nn.Conv1d
        self.conv1 = conv_cls(
            in_channels, out_channels, kernel_size=3, padding=padding, dilation=dilation
        )
        self.bn1 = nn.BatchNorm1d(out_channels)
        self.conv2 = nn.Conv1d(
            out_channels,
            out_channels,
            kernel_size=3,
            padding=padding,
            dilation=dilation,
        )
        self.bn2 = nn.BatchNorm1d(out_channels)
        self.shortcut = (
            nn.Sequential(
                nn.Conv1d(in_channels, out_channels, kernel_size=1),
                nn.BatchNorm1d(out_channels),
            )
            if in_channels != out_channels
            else nn.Identity()
        )

    def forward(self, x):
        residual = self.shortcut(x)
        out = F.relu(self.bn1(self.conv1(x)), inplace=True)
        out = self.bn2(self.conv2(out))
        return F.relu(out + residual, inplace=True)


class DeepProfileEncoder(nn.Module):
    """Multi-scale one-dimensional profile encoder inspired by DeepPro.

    ``physical_scale`` keeps the receptive field approximately invariant when
    the mileage grid is densified.  For example, changing the input spacing
    from 10 m to 5 m uses ``physical_scale=2``: convolution dilations and
    pooling strides are doubled instead of silently halving every physical
    context window.
    """

    def __init__(
        self,
        in_channels=PROFILE_FEATURE_DIM,
        hidden_dim=224,
        physical_scale=1.0,
    ):
        super().__init__()
        scale = max(1, int(round(float(physical_scale))))
        width = max(64, min(160, hidden_dim // 2))
        branch_width = max(32, hidden_dim // 3)
        self.stem = nn.Sequential(
            nn.Conv1d(
                in_channels,
                width,
                kernel_size=5,
                padding=2 * scale,
                dilation=scale,
            ),
            nn.BatchNorm1d(width),
            nn.ReLU(inplace=True),
        )
        self.branch1 = nn.Sequential(
            DeepProfileBlock(
                width, branch_width, dilation=1 * scale, use_difference=True
            ),
            DeepProfileBlock(
                branch_width, branch_width, dilation=2 * scale, use_difference=True
            ),
        )
        self.branch2 = nn.Sequential(
            nn.AvgPool1d(kernel_size=2 * scale, stride=2 * scale, ceil_mode=True),
            DeepProfileBlock(
                width, branch_width, dilation=1 * scale, use_difference=True
            ),
            DeepProfileBlock(
                branch_width, branch_width, dilation=3 * scale, use_difference=False
            ),
        )
        self.branch3 = nn.Sequential(
            nn.AvgPool1d(kernel_size=4 * scale, stride=4 * scale, ceil_mode=True),
            DeepProfileBlock(
                width, branch_width, dilation=1 * scale, use_difference=True
            ),
            DeepProfileBlock(
                branch_width, branch_width, dilation=4 * scale, use_difference=False
            ),
        )
        fused_channels = branch_width * 3
        self.fuse = nn.Sequential(
            nn.Conv1d(fused_channels, hidden_dim, kernel_size=1),
            nn.BatchNorm1d(hidden_dim),
            nn.ReLU(inplace=True),
            DeepProfileBlock(
                hidden_dim, hidden_dim, dilation=2 * scale, use_difference=False
            ),
            DeepProfileBlock(
                hidden_dim, hidden_dim, dilation=6 * scale, use_difference=False
            ),
        )

    def forward(self, profile):
        length = profile.shape[-1]
        x = self.stem(profile)
        b1 = self.branch1(x)
        b2 = F.interpolate(
            self.branch2(x), size=length, mode="linear", align_corners=False
        )
        b3 = F.interpolate(
            self.branch3(x), size=length, mode="linear", align_corners=False
        )
        return self.fuse(torch.cat([b1, b2, b3], dim=1))


MODEL_ARCHITECTURE = "deep_profile_full_ugs_multi_v1"


SEGMENT_NAMES = tuple(MULTI_SEGMENT_NAMES)


BOUNDARY_NAMES = ("ZH", "HY", "YH", "HZ")


@dataclass
class FullUGSConfig:
    hidden_dim: int = 224
    profile_scale: float = 1.0
    num_bins: int = 17
    grid_alpha: float = 2.0
    grid_beta: float = 1.0
    candidate_radius: int = 2
    # Optional second-stage distribution head.  The coarse head keeps its
    # original wide range, while this head predicts a small additive residual
    # in coarse-grid units (0.2 == +/-2 m on the standard 10 m grid).
    fine_num_bins: int = 0
    fine_grid_alpha: float = 0.2
    fine_grid_beta: float = 1.0
    lambda_fine_localization: float = 1.0
    lambda_fine_metric: float = 0.5
    lambda_fine_no_harm: float = 1.0
    freeze_base_for_fine: bool = False
    lambda_seg: float = 1.0
    lambda_presence: float = 0.20
    lambda_localization: float = 1.0
    lambda_um: float = 0.50
    lambda_ur: float = 0.50
    ur_rho: float = 0.50
    presence_positive_weight: float = 18.0
    # Optional presence calibration objectives.  Defaults preserve every
    # historical checkpoint/training command.  The v22 launcher enables them
    # to suppress rollout false peaks before boundary offset decoding.
    presence_focal_gamma: float = 2.0
    presence_ohem_negative_ratio: float = 0.0
    presence_rank_margin: float = 0.0
    presence_rank_exclusion_radius: int = 2
    lambda_presence_rank: float = 0.0
    lambda_presence_transition: float = 0.0
    lambda_presence_shape: float = 0.0
    lambda_presence_competition: float = 0.0
    lambda_presence_false_peak: float = 0.0
    presence_false_peak_threshold: float = 0.20
    presence_false_peak_exclusion_radius: int = 3
    presence_shape_radius: int = 3
    boundary_focus: float = 1.5
    boundary_kernel: int = 5
    uncertainty_focus: float = 0.5
    transition_class_weight: float = 1.5


class PhysicalScaleDeepProfileEncoder(nn.Module):
    """DeepProfile encoder with metre-equivalent receptive fields.

    This definition intentionally lives beside the checkpoint model rather
    than relying on whichever legacy ``railway_planar_ugs_refiner`` happens to
    be imported first by the web overlay.  Its module names and tensor shapes
    match the training-time encoder, so physical-scale checkpoints load
    strictly in both the trainer and the independent inference process.
    """

    def __init__(self, in_channels: int, hidden_dim: int, physical_scale: float):
        super().__init__()
        scale = max(1, int(round(float(physical_scale))))
        width = max(64, min(160, hidden_dim // 2))
        branch_width = max(32, hidden_dim // 3)
        self.stem = nn.Sequential(
            nn.Conv1d(
                in_channels,
                width,
                kernel_size=5,
                padding=2 * scale,
                dilation=scale,
            ),
            nn.BatchNorm1d(width),
            nn.ReLU(inplace=True),
        )
        self.branch1 = nn.Sequential(
            DeepProfileBlock(
                width, branch_width, dilation=1 * scale, use_difference=True
            ),
            DeepProfileBlock(
                branch_width,
                branch_width,
                dilation=2 * scale,
                use_difference=True,
            ),
        )
        self.branch2 = nn.Sequential(
            nn.AvgPool1d(
                kernel_size=2 * scale,
                stride=2 * scale,
                ceil_mode=True,
            ),
            DeepProfileBlock(
                width, branch_width, dilation=1 * scale, use_difference=True
            ),
            DeepProfileBlock(
                branch_width,
                branch_width,
                dilation=3 * scale,
                use_difference=False,
            ),
        )
        self.branch3 = nn.Sequential(
            nn.AvgPool1d(
                kernel_size=4 * scale,
                stride=4 * scale,
                ceil_mode=True,
            ),
            DeepProfileBlock(
                width, branch_width, dilation=1 * scale, use_difference=True
            ),
            DeepProfileBlock(
                branch_width,
                branch_width,
                dilation=4 * scale,
                use_difference=False,
            ),
        )
        self.fuse = nn.Sequential(
            nn.Conv1d(branch_width * 3, hidden_dim, kernel_size=1),
            nn.BatchNorm1d(hidden_dim),
            nn.ReLU(inplace=True),
            DeepProfileBlock(
                hidden_dim,
                hidden_dim,
                dilation=2 * scale,
                use_difference=False,
            ),
            DeepProfileBlock(
                hidden_dim,
                hidden_dim,
                dilation=6 * scale,
                use_difference=False,
            ),
        )

    def forward(self, profile: torch.Tensor) -> torch.Tensor:
        length = profile.shape[-1]
        x = self.stem(profile)
        b1 = self.branch1(x)
        b2 = F.interpolate(
            self.branch2(x), size=length, mode="linear", align_corners=False
        )
        b3 = F.interpolate(
            self.branch3(x), size=length, mode="linear", align_corners=False
        )
        return self.fuse(torch.cat([b1, b2, b3], dim=1))


class FullUGSMultiUnitSegmenter(nn.Module):
    """Four-class segmenter with independent boundary and UGS offset heads."""

    def __init__(self, config: FullUGSConfig):
        super().__init__()
        self.config = config
        self.architecture = MODEL_ARCHITECTURE
        self.profile_feature_dim = PROFILE_FEATURE_DIM
        if int(round(float(config.profile_scale))) <= 1:
            self.profile_encoder = DeepProfileEncoder(
                PROFILE_FEATURE_DIM,
                config.hidden_dim,
            )
        else:
            self.profile_encoder = PhysicalScaleDeepProfileEncoder(
                PROFILE_FEATURE_DIM,
                config.hidden_dim,
                config.profile_scale,
            )
        self.seg_head = nn.Conv1d(
            config.hidden_dim,
            len(SEGMENT_NAMES),
            kernel_size=1,
        )
        # Four independent presence channels permit multiple boundary types to
        # share one coarse 10 m sample point.
        self.boundary_presence_head = nn.Conv1d(
            config.hidden_dim,
            len(BOUNDARY_NAMES),
            kernel_size=1,
        )
        self.boundary_offset_head = nn.Conv1d(
            config.hidden_dim,
            len(BOUNDARY_NAMES) * config.num_bins,
            kernel_size=1,
        )
        self.fine_boundary_offset_head: Optional[nn.Conv1d]
        if int(config.fine_num_bins) >= 3:
            self.fine_boundary_offset_head = nn.Conv1d(
                config.hidden_dim,
                len(BOUNDARY_NAMES) * int(config.fine_num_bins),
                kernel_size=1,
            )
            # A uniform symmetric distribution decodes to exactly zero.  The
            # hierarchical model therefore starts as an identity refinement
            # of the proven coarse checkpoint.
            nn.init.zeros_(self.fine_boundary_offset_head.weight)
            nn.init.zeros_(self.fine_boundary_offset_head.bias)
        else:
            self.fine_boundary_offset_head = None

    def encode_points(self, points: torch.Tensor) -> torch.Tensor:
        profile = point_profile_features(points).transpose(1, 2)
        return self.profile_encoder(profile)

    def heads_from_features(
        self,
        encoded: torch.Tensor,
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        seg_logits = self.seg_head(encoded).transpose(1, 2)
        presence_logits = self.boundary_presence_head(encoded).transpose(1, 2)
        batch, _, length = encoded.shape
        offset_logits = self.boundary_offset_head(encoded)
        offset_logits = offset_logits.view(
            batch,
            len(BOUNDARY_NAMES),
            self.config.num_bins,
            length,
        ).permute(0, 3, 1, 2)
        return seg_logits, presence_logits, offset_logits

    def forward_full(
        self,
        points: torch.Tensor,
        feature_delta: Optional[torch.Tensor] = None,
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        encoded = self.encode_points(points)
        used_features = encoded if feature_delta is None else encoded + feature_delta
        return (*self.heads_from_features(used_features), encoded)

    def fine_offsets_from_features(
        self,
        encoded: torch.Tensor,
    ) -> Optional[torch.Tensor]:
        if self.fine_boundary_offset_head is None:
            return None
        batch, _, length = encoded.shape
        logits = self.fine_boundary_offset_head(encoded)
        return logits.view(
            batch,
            len(BOUNDARY_NAMES),
            int(self.config.fine_num_bins),
            length,
        ).permute(0, 3, 1, 2)

    def segment_from_points(self, points: torch.Tensor) -> torch.Tensor:
        return self.heads_from_features(self.encode_points(points))[0]

    def forward(self, points: torch.Tensor) -> torch.Tensor:
        return self.segment_from_points(points)


SUPPORT_FEATURE_NAMES = (
    "raw_gap_excess",
    "nearest_raw_anchor_distance",
    "inside_route",
)


ANGLE_FEATURE_NAMES = (
    "turn_sin_1",
    "turn_cos_1",
    "curvature_1",
    "turn_sin_3",
    "turn_cos_3",
    "curvature_3",
)


def _shift(points: torch.Tensor, steps: int) -> torch.Tensor:
    """Replicate-pad a point sequence by an integer step count."""
    if steps == 0:
        return points
    if steps > 0:
        return torch.cat(
            (points[:, :1].expand(-1, steps, -1), points[:, :-steps]), dim=1
        )
    steps = -steps
    return torch.cat((points[:, steps:], points[:, -1:].expand(-1, steps, -1)), dim=1)


def angle_features(points_xy: torch.Tensor) -> torch.Tensor:
    """Return stable signed-turn and curvature evidence for ``[B,N,2]`` points."""
    if points_xy.ndim != 3 or points_xy.shape[-1] != 2:
        raise ValueError(f"expected [B,N,2], got {tuple(points_xy.shape)}")
    channels: list[torch.Tensor] = []
    for steps, angle_scale in ((1, 0.030), (3, 0.090)):
        previous = _shift(points_xy, steps)
        following = _shift(points_xy, -steps)
        backward = points_xy - previous
        forward = following - points_xy
        cross = backward[..., 0] * forward[..., 1] - backward[..., 1] * forward[..., 0]
        dot = (backward * forward).sum(dim=-1)
        angle = torch.atan2(cross, dot)
        # The angle pair preserves direction; the bounded proxy emphasizes
        # small-radius curves while remaining well behaved under noise.
        channels.extend((angle.sin(), angle.cos(), torch.tanh(angle / angle_scale)))
    return torch.stack(channels, dim=-1)


MULTISCALE_FEATURE_NAMES = tuple(ANGLE_FEATURE_NAMES) + (
    "turn_sin_8",
    "turn_cos_8",
    "curvature_8",
    "turn_sin_16",
    "turn_cos_16",
    "curvature_16",
)


MULTISCALE_FEATURE_COUNT = len(MULTISCALE_FEATURE_NAMES)


ENHANCED_ARCHITECTURE = "deep_profile_full_ugs_multiscale_angle_v9"


def multiscale_angle_features(points_xy: torch.Tensor) -> torch.Tensor:
    """Return V7 plus wider signed-turn features for ``[B,N,2]`` points."""
    if points_xy.ndim != 3 or points_xy.shape[-1] != 2:
        raise ValueError(f"expected [B,N,2], got {tuple(points_xy.shape)}")
    channels = [angle_features(points_xy)]
    for steps, angle_scale in ((8, 0.240), (16, 0.480)):
        previous = _shift(points_xy, steps)
        following = _shift(points_xy, -steps)
        backward = points_xy - previous
        forward = following - points_xy
        cross = backward[..., 0] * forward[..., 1] - backward[..., 1] * forward[..., 0]
        dot = (backward * forward).sum(dim=-1)
        angle = torch.atan2(cross, dot)
        channels.append(
            torch.stack(
                (angle.sin(), angle.cos(), torch.tanh(angle / angle_scale)), dim=-1
            )
        )
    return torch.cat(channels, dim=-1)


class InitialSegmentation(FullUGSMultiUnitSegmenter):
    """Multiscale segmentation network with coarse and fine boundary heads."""

    def __init__(self, config: FullUGSConfig):
        super().__init__(config)
        channels = (
            PROFILE_FEATURE_DIM + len(SUPPORT_FEATURE_NAMES) + MULTISCALE_FEATURE_COUNT
        )
        if int(round(float(config.profile_scale))) <= 1:
            self.profile_encoder = DeepProfileEncoder(channels, config.hidden_dim)
        else:
            self.profile_encoder = PhysicalScaleDeepProfileEncoder(
                channels, config.hidden_dim, config.profile_scale
            )
        self.profile_feature_dim = channels
        self.architecture = ENHANCED_ARCHITECTURE

    def encode_points(self, points: torch.Tensor) -> torch.Tensor:
        xy = points[..., :2]
        profile = point_profile_features(xy)
        support_end = 2 + len(SUPPORT_FEATURE_NAMES)
        if points.shape[-1] >= support_end:
            support = points[..., 2:support_end]
        else:
            support = points.new_zeros((*points.shape[:2], len(SUPPORT_FEATURE_NAMES)))
        if points.shape[-1] >= support_end + MULTISCALE_FEATURE_COUNT:
            angles = points[..., support_end : support_end + MULTISCALE_FEATURE_COUNT]
        else:
            angles = multiscale_angle_features(xy)
        return self.profile_encoder(
            torch.cat((profile, support, angles), dim=-1).transpose(1, 2)
        )

    def predict_heads(self, points: torch.Tensor) -> dict[str, torch.Tensor | None]:
        """Return segment, presence, coarse offset and fine offset logits."""
        segments, presence, offsets, encoded = self.forward_full(points)
        return {
            "segment_logits": segments,
            "presence_logits": presence,
            "offset_logits": offsets,
            "fine_offset_logits": self.fine_offsets_from_features(encoded),
        }
