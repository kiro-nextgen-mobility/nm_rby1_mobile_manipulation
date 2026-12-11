"""Select observed simulator samples without interpolation or timestamp edits."""
import math


def nearest_sim_sample(samples, simulation_time_s, max_delta_s=.04):
    target, limit = float(simulation_time_s), float(max_delta_s)
    if not math.isfinite(target) or not 0 < limit <= .04:
        raise ValueError('A finite target and at most 40ms simulation skew are required')
    candidates = [sample for sample in samples
                  if isinstance(sample['data'].get('simulation_time_s'), (int, float))
                  and math.isfinite(sample['data']['simulation_time_s'])]
    if not candidates:
        return None
    best = min(reversed(candidates), key=lambda s:abs(s['data']['simulation_time_s']-target))
    delta = abs(best['data']['simulation_time_s']-target)
    if delta > limit:
        return None
    return dict(best, requested_simulation_time_s=target, sim_time_delta_s=delta)
