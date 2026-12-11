"""Retiming of a geometric joint path without a time penalty per waypoint.

Joint position is a geometric spline composed with one global
smoothstep progress law.  Thus inserting more points on a straight segment does
not introduce either stops or a new acceleration ramp at every point.  Joint
and translation limits are checked at extrema of the actual composed
polynomials, not merely at waypoint differences. The default shape preserving
PCHIP can be replaced with a C2 cubic after the caller checks its geometry.  Optional rotation limits use
the interpolated SO(3) path.  Robot FK is deliberately outside this module;
callers can additionally check FK of ``result.curve`` and use ``scaled``.
"""
from dataclasses import dataclass, replace

import numpy as np
from numpy.polynomial import Polynomial
from scipy.interpolate import PchipInterpolator, CubicSpline
from scipy.optimize import brentq, minimize_scalar
from scipy.spatial.transform import Rotation, RotationSpline


def _progress(r):
    return r * r * (3.0 - 2.0 * r)


def _inverse_progress(s):
    # Stable, monotonic inversion, including exact endpoints.
    return np.asarray([0.0 if x <= 0 else 1.0 if x >= 1 else
                       brentq(lambda r: _progress(r) - x, 0.0, 1.0)
                       for x in np.asarray(s).ravel()]).reshape(np.shape(s))


class ProgressCurve:
    """Callable C1 joint curve with the scipy-style derivative interface."""

    def __init__(self, geometry, duration, constant=None, order=0):
        self.geometry = geometry
        self.duration = float(duration)
        self.constant = constant
        self.order = order

    def derivative(self, nu=1):
        order = self.order + int(nu)
        if order not in (0, 1, 2):
            raise ValueError('Only position, velocity and acceleration are supported')
        return ProgressCurve(self.geometry, self.duration, self.constant, order)

    def __call__(self, times):
        t = np.asarray(times, dtype=float)
        if self.constant is not None:
            value = self.constant if self.order == 0 else np.zeros_like(self.constant)
            return np.broadcast_to(value, t.shape + value.shape).copy()
        r = np.clip(t / self.duration, 0.0, 1.0)
        s = _progress(r)
        if self.order == 0:
            return self.geometry(s)
        ds = 6.0 * r * (1.0 - r) / self.duration
        result = self.geometry.derivative()(s) * ds[..., None]
        if self.order == 2:
            dds = (6.0 - 12.0 * r) / self.duration**2
            result = (self.geometry.derivative(2)(s) * ds[..., None]**2 +
                      self.geometry.derivative()(s) * dds[..., None])
        outside = (t < 0.0) | (t > self.duration)
        return np.where(outside[..., None], 0.0, result)


@dataclass(frozen=True)
class TimedJointPath:
    positions: np.ndarray
    retained_indices: np.ndarray
    times: np.ndarray
    curve: ProgressCurve
    duration: float
    duration_scale: float
    measured_limits: dict

    @property
    def durations(self):
        return np.diff(self.times)

    def scaled(self, factor):
        """Stretch the complete trajectory after an additional FK check."""
        factor = float(factor)
        if not np.isfinite(factor) or factor < 1.0:
            raise ValueError('A safety retime factor must be finite and >= 1')
        metrics = dict(self.measured_limits)
        for key, value in metrics.items():
            if key.endswith('_speed') or key.endswith('_speed_ratio'):
                metrics[key] = np.asarray(value) / factor
            elif key.endswith('_acceleration') or key.endswith('_acceleration_ratio'):
                metrics[key] = np.asarray(value) / factor**2
        return replace(self, times=self.times * factor,
                       duration=self.duration * factor,
                       duration_scale=self.duration_scale * factor,
                       curve=ProgressCurve(self.curve.geometry, self.duration * factor,
                                           self.curve.constant), measured_limits=metrics)


def _positive_limit(value, dimensions, name):
    result = np.broadcast_to(np.asarray(value, dtype=float), (dimensions,)).copy()
    if not np.all(np.isfinite(result)) or np.any(result <= 0.0):
        raise ValueError(name + ' must contain finite positive limits')
    return result


def _real_unit_roots(poly):
    if poly.degree() <= 0:
        return np.empty(0)
    roots = poly.roots()
    return np.asarray([z.real for z in roots if abs(z.imag) < 1e-7 and 0 < z.real < 1])


def _component_peak(polynomials):
    return np.asarray([max(abs(p(np.r_[0.0, 1.0, _real_unit_roots(p.deriv())])))
                       for p in polynomials])


def _norm_peak(polynomials):
    squared_norm = sum((p * p for p in polynomials), Polynomial([0.0]))
    candidates = np.r_[0.0, 1.0, _real_unit_roots(squared_norm.deriv())]
    return float(np.sqrt(max(0.0, np.max(squared_norm(candidates)))))


def _polynomial_peaks(geometry, parameters, progress_times, norm=False):
    """Exact extrema of cubic-geometry(smoothstep(t)) in total time."""
    dimensions = geometry.c.shape[-1]
    speed = 0.0 if norm else np.zeros(dimensions)
    acceleration = 0.0 if norm else np.zeros(dimensions)
    for i, (r0, r1) in enumerate(zip(progress_times, progress_times[1:])):
        span = r1 - r0
        r = Polynomial([r0, span])
        local_s = 3.0 * r * r - 2.0 * r * r * r - parameters[i]
        c = geometry.c[:, i, :]
        positions = [((Polynomial([a]) * local_s + b) * local_s + d) * local_s + e
                     for a, b, d, e in c.T]
        velocities = [p.deriv() / span for p in positions]
        accelerations = [v.deriv() / span for v in velocities]
        peak = _norm_peak if norm else _component_peak
        speed = np.maximum(speed, peak(velocities))
        acceleration = np.maximum(acceleration, peak(accelerations))
    return speed, acceleration


def _angular_peaks(rotation_geometry, progress_times):
    # RotationSpline supplies angular velocity/acceleration w.r.t. s. Apply the
    # chain rule, then resolve extrema inside each geometric interval. The
    # dense bracketing is independent of the caller's control loop frequency.
    def values(r):
        r = np.asarray(r)
        s = _progress(r)
        ds = 6.0 * r * (1.0 - r)
        dds = 6.0 - 12.0 * r
        w = rotation_geometry(s, 1)
        a = rotation_geometry(s, 2)
        return (np.linalg.norm(w * ds[..., None], axis=-1),
                np.linalg.norm(a * ds[..., None]**2 + w * dds[..., None], axis=-1))

    maxima = np.zeros(2)
    for left, right in zip(progress_times, progress_times[1:]):
        grid = np.linspace(left, right, 17)
        peaks = values(grid)
        for order in (0, 1):
            samples = peaks[order]
            maxima[order] = max(maxima[order], float(np.max(samples)))
            for j in range(1, len(grid) - 1):
                if samples[j] >= samples[j - 1] and samples[j] >= samples[j + 1]:
                    optimum = minimize_scalar(lambda r: -values(r)[order],
                                              bounds=(grid[j - 1], grid[j + 1]),
                                              method='bounded', options={'xatol': 1e-12})
                    maxima[order] = max(maxima[order], -float(optimum.fun))
    return maxima


def retime_joint_path(positions, ee_transforms=None, *, joint_speed_rad_s,
                      joint_acceleration_rad_s2, ee_speed_m_s=None,
                      ee_acceleration_m_s2=None, angular_speed_rad_s=None,
                      angular_acceleration_rad_s2=None, path_parameters=None, geometry_spline="pchip"):
    """Return a rest-to-rest C1 trajectory satisfying common motion limits.

    ``positions`` is (N, J); scalar or J-vector joint limits are accepted.
    Optional (N, 4, 4) EE transforms constrain translation and SO(3) rotation.
    Timestamps index the supplied geometry, and have no minimum per-waypoint
    duration. EE bounds refer to the sampled EE geometric model; actual robot
    FK of the joint curve should also be checked by the integrating caller.
    ``path_parameters`` optionally preserves a previously checked geometric
    parameterization when removing redundant IK samples.
    """
    q = np.asarray(positions, dtype=float)
    if q.ndim != 2 or len(q) == 0 or not np.all(np.isfinite(q)):
        raise ValueError('positions must be a nonempty finite (N, J) array')
    vlim = _positive_limit(joint_speed_rad_s, q.shape[1], 'joint speed')
    alim = _positive_limit(joint_acceleration_rad_s2, q.shape[1], 'joint acceleration')
    optional = {'ee_speed': ee_speed_m_s, 'ee_acceleration': ee_acceleration_m_s2,
                'angular_speed': angular_speed_rad_s,
                'angular_acceleration': angular_acceleration_rad_s2}
    for key, value in optional.items():
        if value is not None:
            _positive_limit(value, 1, key)
    if ee_transforms is None and any(v is not None for v in optional.values()):
        raise ValueError('EE limits require ee_transforms')
    ee = None if ee_transforms is None else np.asarray(ee_transforms, dtype=float)
    if ee is not None and (ee.shape != (len(q), 4, 4) or not np.all(np.isfinite(ee))):
        raise ValueError('ee_transforms must be finite with shape (N, 4, 4)')

    edge = np.max(np.abs(np.diff(q, axis=0)) / vlim, axis=1)
    if ee is not None and len(q) > 1:
        translation = np.linalg.norm(np.diff(ee[:, :3, 3], axis=0), axis=1)
        rotations = Rotation.from_matrix(ee[:, :3, :3])
        angles = (rotations[:-1].inv() * rotations[1:]).magnitude()
        # Geometry still needs a nonzero parameter for EE-only changes when a
        # caller supplies only acceleration bounds.
        edge = np.maximum(edge, translation / (ee_speed_m_s or 1.0))
        edge = np.maximum(edge, angles / (angular_speed_rad_s or 1.0))
    retained = np.r_[0, np.flatnonzero(edge > 1e-12) + 1].astype(int)
    q = q[retained]
    if ee is not None:
        ee = ee[retained]
    if len(q) == 1:
        return TimedJointPath(q.copy(), retained, np.array([0.0]),
                              ProgressCurve(None, 0.0, q[0].copy()), 0.0, 1.0,
                              dict(joint_speed=np.zeros(q.shape[1]),
                                   joint_acceleration=np.zeros(q.shape[1])))
    moving_edge = edge[edge > 1e-12]
    initial_duration = float(np.sum(moving_edge))
    if path_parameters is None:
        parameters = np.r_[0.0, np.cumsum(moving_edge)] / initial_duration
    else:
        supplied = np.asarray(path_parameters, dtype=float)
        if supplied.shape != (len(positions),) or not np.all(np.isfinite(supplied)):
            raise ValueError('path_parameters must be a finite vector matching positions')
        parameters = supplied[retained]
        if np.any(np.diff(parameters) <= 0):
            raise ValueError('path_parameters must be strictly increasing for moving points')
        parameters = (parameters - parameters[0]) / (parameters[-1] - parameters[0])
    parameters[-1] = 1.0
    progress_times = _inverse_progress(parameters)
    if geometry_spline == 'pchip':
        geometry = PchipInterpolator(parameters, q, axis=0)
    elif geometry_spline == 'cubic':
        geometry = CubicSpline(parameters, q, axis=0, bc_type='natural')
    else:
        raise ValueError('geometry_spline must be pchip or cubic')
    jv, ja = _polynomial_peaks(geometry, parameters, progress_times)
    duration = max(float(np.max(jv / vlim)), float(np.sqrt(np.max(ja / alim))), 1e-6)
    peaks = dict(joint_speed=jv, joint_acceleration=ja)
    if ee is not None:
        translation_geometry = PchipInterpolator(parameters, ee[:, :3, 3], axis=0)
        tv, ta = _polynomial_peaks(translation_geometry, parameters, progress_times, norm=True)
        peaks.update(ee_speed=tv, ee_acceleration=ta)
        if ee_speed_m_s is not None:
            duration = max(duration, tv / ee_speed_m_s)
        if ee_acceleration_m_s2 is not None:
            duration = max(duration, np.sqrt(ta / ee_acceleration_m_s2))
        if angular_speed_rad_s is not None or angular_acceleration_rad_s2 is not None:
            av, aa = _angular_peaks(RotationSpline(parameters, Rotation.from_matrix(ee[:, :3, :3])), progress_times)
            peaks.update(angular_speed=av, angular_acceleration=aa)
            if angular_speed_rad_s is not None:
                duration = max(duration, av / angular_speed_rad_s)
            if angular_acceleration_rad_s2 is not None:
                duration = max(duration, np.sqrt(aa / angular_acceleration_rad_s2))
    duration *= 1.0 + 1e-8
    for key in peaks:
        peaks[key] = np.asarray(peaks[key]) / duration**(2 if key.endswith('acceleration') else 1)
    peaks.update(joint_speed_ratio=float(np.max(peaks['joint_speed'] / vlim)),
                 joint_acceleration_ratio=float(np.max(peaks['joint_acceleration'] / alim)))
    return TimedJointPath(q.copy(), retained, progress_times * duration,
                          ProgressCurve(geometry, duration), float(duration),
                          float(duration / initial_duration), peaks)
