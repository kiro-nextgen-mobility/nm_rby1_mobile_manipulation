"""SO(3) references and explicit tool-frame conversion for manual pose goals."""
import math
import numpy as np
from .geometry import limit_norm, rotation_log


def rotation_exp(vector):
    vector = np.asarray(vector, dtype=float)
    angle = float(np.linalg.norm(vector))
    K = np.array([[0., -vector[2], vector[1]], [vector[2], 0., -vector[0]], [-vector[1], vector[0], 0.]])
    if angle < 1e-8:
        return np.eye(3) + K + .5 * K @ K
    return np.eye(3) + np.sin(angle) / angle * K + (1 - np.cos(angle)) / angle**2 * K @ K


def normalized_quaternion(value):
    q = np.asarray(value, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError('Orientation must contain four finite quaternion values in xyzw order')
    scale = float(np.max(np.abs(q)))
    if scale < 1e-8:
        raise ValueError('Orientation quaternion must be nonzero')
    scaled = q / scale
    return scaled / np.linalg.norm(scaled)


def quaternion_rotation(value):
    x, y, z, w = normalized_quaternion(value)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def grasp_to_ee(world_grasp, ee_to_grasp):
    """T_world_ee = T_world_grasp @ inverse(T_ee_grasp).

    ee_to_grasp is the calibrated fixed transform from ee_right to the grasp/TCP
    frame. Identity means a virtual TCP coincident with ee_right, not a gripper
    calibration. Callers must explicitly specify that convention.
    """
    poses = [np.asarray(x, dtype=float) for x in (world_grasp, ee_to_grasp)]
    for pose in poses:
        if pose.shape != (4, 4) or not np.all(np.isfinite(pose)):
            raise ValueError('Tool transforms must be finite 4x4 poses')
        if not np.allclose(pose[3], [0, 0, 0, 1]) or not np.allclose(pose[:3,:3].T @ pose[:3,:3], np.eye(3), atol=1e-7) or not np.isclose(np.linalg.det(pose[:3,:3]), 1):
            raise ValueError('Tool transforms must be proper rigid transforms')
    return poses[0] @ np.linalg.inv(poses[1])


class SmoothOrientationReference:
    """World-frame angular speed/acceleration limited, shortest-rotation reference."""
    def __init__(self, rotation, max_speed=.15, max_acceleration=.30, frequency=4.):
        self.max_speed = float(max_speed)
        self.max_acceleration = float(max_acceleration)
        self.frequency = float(frequency)
        self.reset(rotation)

    def reset(self, rotation):
        self.rotation = np.array(rotation, dtype=float, copy=True)
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)

    def step(self, target, dt, speed_scale=1.):
        if dt <= 0:
            return self.rotation.copy()
        error = rotation_log(np.asarray(target) @ self.rotation.T)
        acceleration = limit_norm(self.frequency**2 * error - 2*self.frequency*self.velocity, self.max_acceleration)
        cap = self.max_speed * float(np.clip(speed_scale, 0., 1.))
        proposed = limit_norm(self.velocity + acceleration*dt, cap)
        velocity = self.velocity + limit_norm(proposed-self.velocity, self.max_acceleration*dt)
        self.rotation = rotation_exp(.5*(self.velocity+velocity)*dt) @ self.rotation
        self.acceleration = (velocity-self.velocity)/dt
        self.velocity = velocity
        return self.rotation.copy()


def rotation_quaternion(matrix):
    """Convert a 3x3 rotation to ROS xyzw, including rotations near pi."""
    r = [[float(value) for value in row] for row in matrix]
    if len(r) != 3 or any(len(row) != 3 for row in r):
        raise ValueError('rotation must be 3x3')
    if not all(math.isfinite(value) for row in r for value in row):
        raise ValueError('rotation must be finite')
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0.0:
        s = math.sqrt(1.0 + trace) * 2.0
        q = [(r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s,
             (r[1][0] - r[0][1]) / s, 0.25 * s]
    else:
        axis = max(range(3), key=lambda index: r[index][index])
        other = (axis + 1) % 3
        last = (axis + 2) % 3
        s = math.sqrt(max(0.0, 1.0 + r[axis][axis] - r[other][other] - r[last][last])) * 2.0
        if s < 1e-12:
            raise ValueError('rotation has no valid quaternion')
        q = [0.0, 0.0, 0.0, 0.0]
        q[axis] = 0.25 * s
        q[other] = (r[other][axis] + r[axis][other]) / s
        q[last] = (r[last][axis] + r[axis][last]) / s
        q[3] = (r[last][other] - r[other][last]) / s
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1e-12:
        raise ValueError('rotation has no valid quaternion')
    return [value / norm for value in q]
