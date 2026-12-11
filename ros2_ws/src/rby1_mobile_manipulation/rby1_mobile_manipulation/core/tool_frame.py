"""Fixed tool frames and body-Jacobian transport, angular rows followed by linear."""
import numpy as np


class FixedToolFrame:
    def __init__(self, config=None):
        self.enabled = bool(config and config.get('enabled', False))
        self.frame_id = config['frame_id'] if self.enabled else 'ee_right'
        self.transform = np.array(config['ee_to_tcp'], dtype=float) if self.enabled else np.eye(4)
        t = self.transform
        if (t.shape != (4, 4) or not np.all(np.isfinite(t))
                or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-10)
                or not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-8)
                or not np.isclose(np.linalg.det(t[:3,:3]), 1., atol=1e-8)):
            raise ValueError('ee_to_tcp must be a finite proper rigid transform')
        if not isinstance(self.frame_id, str) or not self.frame_id:
            raise ValueError('TCP frame_id must be nonempty')

    def pose(self, base_to_ee):
        return np.asarray(base_to_ee) @ self.transform if self.enabled else np.asarray(base_to_ee)

    def body_jacobian(self, ee_jacobian):
        if not self.enabled:
            return np.asarray(ee_jacobian)
        p = self.transform[:3, 3]
        cross = np.array([[0., -p[2], p[1]], [p[2], 0., -p[0]], [-p[1], p[0], 0.]])
        rotation = self.transform[:3,:3].T
        jacobian = np.asarray(ee_jacobian)
        return np.vstack([rotation @ jacobian[:3], rotation @ (jacobian[3:] - cross @ jacobian[:3])])
