# Railway alignment networks

This PyTorch package contains the three networks used for railway horizontal alignment reconstruction and their pretrained inference weights.

| Network | Core source | Released weights |
| --- | --- | --- |
| Initial segmentation with multiscale profile features | [segmentation.py](railway_networks/segmentation.py) | [initial_segmentation.pth](railway_networks/weights/initial_segmentation.pth) |
| Single-unit parameter refinement | [local.py](railway_networks/local.py) | [single_unit_refinement.pth](railway_networks/weights/single_unit_refinement.pth) |
| M70 route-wide graph coordination | [global_coordination.py](railway_networks/global_coordination.py) | [m70.pth](railway_networks/weights/m70.pth) |

The package takes model-ready tensors. An application starting from survey points must supply the corresponding sampling and support features, boundary decoding, analytical initialization, and guarded local actions. See the input contracts below.

## Install and verify

Run these commands from the repository root with Python 3.10 or later.

```sh
python -m pip install ./RailwayNetworks
python -m railway_networks.smoke
```

The smoke check loads all three distributed checkpoints and runs them on small synthetic inputs.

## Input contracts

- **Initial segmentation.** `load_initial_segmentation()` returns the checkpoint-matched network. Call `model.predict_heads(points)` with float32 `[batch, samples, channels]` tensors. Use the 10 m grid and 1,201 samples for the trained window configuration. The first two channels are XY. The next three are observation-support features in `SUPPORT_FEATURE_NAMES` order. The 12 angle features can be appended or computed by the network. The XY-only convenience path uses zero support values. The output contains segment, boundary presence, coarse offset and fine offset logits. The four boundary types are ZH, HY, YH and HZ.
- **Single-unit refinement.** `load_local_refinement()` returns the V90 network and its geometry scales. The model accepts a float32 `[units, 1002]` tensor. `build_local_input` packs the 490 prepared unit features with four 128-bin channels in the trained order. The channels contain the initial log-radius representation, circular support, transition support, and a repeat of the first channel. The output has four normalized corrections for tangent-frame PI displacement, normal-frame PI displacement, log radius and log transition length, plus three auxiliary direction logits per correction. The forward pass returns unguarded actions.
- **M70 route-wide coordination.** `load_m70()` returns the model and geometry scales. Use `make_route_record` with original XY observations and their stations, analytical geometry, the 1,002 local features per unit, and guarded local actions expressed in the original route frame. Geometry keys are `pi_xy`, `radius_values`, `spiral_values`, `start_point` and `end_point`. Use metres for coordinates, stations, radii and lengths. `predict_route_actions(model, records, physics)` returns a `[batch, units, 4]` tensor in that frame. Batch routes with the same unit count and distinct IDs. M70 uses observed residual refresh, geometry-dependent step damping, and a coupled final direction. Its coupled geometry sketch uses PyTorch autograd during the forward pass, so call it outside `torch.inference_mode()`.

## Checkpoint provenance

The released files contain the original model tensors and inference configuration. The [checkpoint manifest](railway_networks/weights/manifest.json) records the original checkpoint hash and the SHA-256 of each distributed file. The [source manifest](source_sha256.json) identifies the frozen CM3 implementations from which the model and geometry routines were extracted.

M70 uses the inference path under which its weights were trained. The count-saturation adapter used in the separate out-of-range experiments belongs to that evaluation workflow.

## Synthetic route generation

The [simulation module](railway_networks/simulation/) generates tangent, transition and circular-arc chains, sampled observations with calibrated disturbances, and labeled stage-one windows on the 10 m grid.

```sh
python -m pip install "./RailwayNetworks[simulation]"
python -m railway_networks.simulation.generate --output synthetic-demo --units 10 40 70 --count 2 --seed 20261019
```

Use `--domain difficult` for small-radius and larger-turn geometry, or `--profile alignment91` for the second calibrated disturbance profile. The output contains a JSONL route index and one PyTorch file per route with design parameters, raw observations and resampled windows. A new output directory is required. Use disjoint seed ranges for independently generated splits.

Use `--specs PATH` with your own calibrated JSONL or JSONL.GZ route specifications. Fresh generation uses the packaged geometry and observation routines with a new route roster. Reproducing the original experiment roster requires its original specifications and archived observations.

