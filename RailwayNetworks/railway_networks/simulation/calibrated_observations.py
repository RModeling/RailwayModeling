import math
import random
import torch
from . import cm3_route_specs_runtime_v13_chenghua_sampling_leakfree as runtime
from .empirical_disturbance_scaled_c_20261015 import components, combine

POLICY='empirical_two_profile_scaled_c_no_missing_v1'


_RAW_CACHE={}


def empirical_raw(spec,geometry,settings,*,line_interval_m,curve_interval_m):
 key=(spec['route_id'],spec['geometry_seed'],spec['observation_seed'])
 if key in _RAW_CACHE:return _RAW_CACHE[key]
 _RAW_CACHE.clear()
 raw=runtime._global_noisy_raw_measurements(spec,geometry,dict(noise_sigma_m=0.,missing=False,irregular=False),
      line_interval_m=line_interval_m,curve_interval_m=curve_interval_m)
 station=raw['raw_station_m'];clean=raw['anchor_points_clean'];rng=random.Random(int(spec['geometry_seed'])^0x5EED5EED)
 rng.uniform(-1000,1000);rng.uniform(-1000,1000);angle=rng.uniform(-math.pi,math.pi)
 heading=torch.full_like(station,angle);offset=0.
 for i,length in enumerate(geometry.lengths.double().tolist()):
  kind=int(geometry.segment_pattern[i]);u=(station-offset).clamp(0,length)
  if kind:
   area=u*u/(2*length) if kind==1 else u if kind==2 else u-u*u/(2*length)
   heading+=float(geometry.signs[i//4])/float(geometry.radii[i//4])*area
  offset+=length
 normal=torch.stack((heading.sin(),-heading.cos()),1)
 parts=components(station.numpy()-float(station[0]),spec['empirical_disturbance_profile'],1,spec['empirical_disturbance_seed'])
 total=combine(parts,spec['empirical_disturbance_parameters'])[0][0]*spec['empirical_disturbance_scale']
 residual=torch.from_numpy(total.copy()).double();observed=(clean+normal*residual[:,None]).contiguous()
 raw.update(anchor_points_observed=observed,raw_points=observed,anchor_normal_noise_m=residual)
 _RAW_CACHE[key]=raw;return raw
