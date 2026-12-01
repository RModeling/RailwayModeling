"""Load the released pretrained models with strict tensor checks."""

from pathlib import Path

import torch

from .geometry import GeometryConfig
from .global_coordination import GeometryDampedTwoRound, M70
from .local import DirectParameterV80FeatureNet, DirectV80FeatureGeometryConfig
from .segmentation import FullUGSConfig, InitialSegmentation


def _read(name, checkpoint):
    path = (
        Path(checkpoint)
        if checkpoint is not None
        else Path(__file__).parent / "weights" / name
    )
    return torch.load(path, map_location="cpu", weights_only=True)


def _geometry(payload):
    values = payload["geometry_config"]
    return GeometryConfig(
        **{key: values[key] for key in GeometryConfig.__annotations__}
    )


def load_initial_segmentation(checkpoint=None, device="cpu"):
    """Load the production initial segmentation network in evaluation mode."""
    payload = _read("initial_segmentation.pth", checkpoint)
    model = InitialSegmentation(FullUGSConfig(**payload["full_ugs_config"]))
    model.load_state_dict(payload["model_state_dict"], strict=True)
    return model.to(device).eval()


def load_local_refinement(checkpoint=None, device="cpu"):
    """Load the single-unit network and its action-to-geometry scales."""
    payload = _read("single_unit_refinement.pth", checkpoint)
    model = DirectParameterV80FeatureNet(
        DirectV80FeatureGeometryConfig(**payload["config"])
    )
    model.load_state_dict(payload["model_state_dict"], strict=True)
    return model.to(device).eval(), _geometry(payload)


def load_m70(checkpoint=None, device="cpu"):
    """Load the full two-round coordinator and M70 final direction head."""
    payload = _read("m70.pth", checkpoint)
    state = payload["model_state_dict"]
    prefix = "source.first."
    first = {
        key.removeprefix(prefix): tensor
        for key, tensor in state.items()
        if key.startswith(prefix)
    }
    backbone = GeometryDampedTwoRound(
        {"config": payload["config"], "model_state_dict": first}, adaptive=True
    )
    model = M70(backbone, "legacy")
    model.load_state_dict(state, strict=True)
    return model.to(device).eval(), _geometry(payload)
