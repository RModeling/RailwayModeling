from . import cm3_route_specs_runtime_v11_blind5020_random_internal2 as runtime
from .cm3_stage1_specialized_v6 import support_features_for_spec
from .cm3_fixed_sample_store import content_hash, spec_hash
import torch

WINDOW = dict(output_points=1201, grid_interval_m=10.0,
              line_sampling_interval_m=50.0, curve_sampling_interval_m=20.0,
              window_length_m=12000.0, window_overlap_ratio=0.2)


def absolute_window_stations(window, config):
    # The precise runtime explicitly saves absolute float64 window stations.
    # Legacy v5/v6 saves LOCAL station_m in generate_route, so its absolute
    # float32 query grid must still be recreated exactly as before.
    if window.get("coordinate_generation_policy") == (
            "curve_midpoint_integration_0p25m_float64_v1"):
        stations = window["station_m"].double().contiguous()
        if stations.numel() != window["points"].shape[0]:
            raise RuntimeError("saved window station count does not match points")
        return stations
    return (torch.arange(window["points"].shape[0], dtype=torch.float32)
            * config["grid_interval_m"] + float(window["window_start_m"])).double()


def stitch_saved_windows(spec, windows, config=WINDOW):
    geometry = runtime.geometry_from_spec(spec)
    starts = [float(window["window_start_m"]) for window in windows]
    cuts = [(start + config["window_length_m"] + following) * 0.5
            for start, following in zip(starts, starts[1:])]
    stations = [absolute_window_stations(window, config) for window in windows]
    masks = []
    for index, (window, mileage) in enumerate(zip(windows, stations)):
        left = cuts[index - 1] if index else 0.0
        right = cuts[index] if index < len(cuts) else geometry.total_m
        keep = (mileage >= left) & (mileage < right) & window["inside_route_mask"]
        if index == len(windows) - 1:
            keep |= torch.isclose(mileage, torch.tensor(geometry.total_m, dtype=torch.float64),
                                  rtol=0.0, atol=0.02) & window["inside_route_mask"]
        masks.append(keep)
    full = {key: value for key, value in windows[0].items()
            if key not in {"window_count", "window_start_m", "inside_route_mask",
                           "observation_support", "station_m", "normal_noise_m",
                           "interpolated_noise_xy_m"}}
    for key in ("points", "labels", "normal_noise_m"):
        full[key] = torch.cat([window[key][mask] for window, mask in zip(windows, masks)])
    if "raw_points" in full:
        for window in windows:
            for key in ("raw_station_m", "raw_points", "raw_labels",
                        "anchor_points_observed", "anchor_normal_noise_m"):
                if not torch.equal(window[key], full[key]):
                    raise RuntimeError(f"windows use different raw measurements: {spec['route_id']}")
        support = runtime.raw_segment_support(geometry, full["raw_station_m"])
        if support["insufficient_segments"]:
            raise RuntimeError(f"insufficient raw segment measurements: {spec['route_id']}")
        full["interpolated_noise_xy_m"] = torch.cat([
            window["interpolated_noise_xy_m"][mask] for window, mask in zip(windows, masks)])
    full["station_m"] = torch.cat([station[mask] for station, mask in zip(stations, masks)])
    if full["points"].shape[0] < 2 or not torch.all(full["station_m"][1:] > full["station_m"][:-1]):
        raise RuntimeError(f"invalid stitched station order: {spec['route_id']}")
    if float(full["station_m"][0]) != 0.0 or geometry.total_m - float(full["station_m"][-1]) > config["grid_interval_m"] + 0.02:
        raise RuntimeError(f"stitched observations do not cover route extent: {spec['route_id']}")
    if set(range(len(windows))) != {i for i, mask in enumerate(masks) if mask.any()}:
        raise RuntimeError(f"stitched route lost a window: {spec['route_id']}")
    full["total_m"] = torch.tensor(geometry.total_m, dtype=torch.float64)
    full["fractions"] = full["station_m"].double() / geometry.total_m
    full["boundary_fraction"] = geometry.boundary_fraction
    full["window_owner"] = torch.cat([torch.full((int(mask.sum()),), i, dtype=torch.long)
                                      for i, mask in enumerate(masks)])
    for sample in [full, *windows]:
        for value in sample.values():
            if isinstance(value, torch.Tensor) and not torch.isfinite(value).all():
                raise RuntimeError(f"non-finite saved observation: {spec['route_id']}")
    return full


def build_sample(spec, *, saved_windows=None):
    if saved_windows is None:
        geometry = runtime.geometry_from_spec(spec)
        starts = runtime._window_starts(geometry.total_m, WINDOW["window_length_m"],
                                       WINDOW["window_overlap_ratio"])
        windows = []
        for index in range(len(starts)):
            window_spec = {**spec, "_window_index":index}
            sample = runtime.generate_route(window_spec, **WINDOW)
            sample["observation_support"] = support_features_for_spec(
                window_spec, **{key:value for key, value in WINDOW.items() if key != "output_points"})
            windows.append(sample)
    else:
        windows = saved_windows
    full = stitch_saved_windows(spec, windows)
    return dict(format="cm3_fixed_observations_v1", spec=spec,
                spec_sha256=spec_hash(spec), window_config=WINDOW,
                sample=full, windows=windows,
                content_hashes=[content_hash(sample) for sample in [full, *windows]],
                full_route_source="midpoint_owned_points_from_saved_stage1_windows",
                full_route_station_contract=(
                    "absolute_float64_query_grid_v3" if spec.get("coordinate_generation_policy")
                    == "curve_midpoint_integration_0p25m_float64_v1"
                    else "absolute_float32_query_grid_v2"),
                no_second_observation_generation=True)
