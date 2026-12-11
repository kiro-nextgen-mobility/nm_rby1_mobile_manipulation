"""Forward kinematics shared by fixed-base sink transition planners."""
import numpy as np


def tcp(m, q):
    m.ds.set_q(q)
    m.d.compute_forward_kinematics(m.ds)
    return m.B @ np.array(m.d.compute_transformation(m.ds, 0, 1)) @ m.tool
