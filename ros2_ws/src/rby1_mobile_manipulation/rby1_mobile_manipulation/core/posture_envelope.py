"""Small joint-velocity QP for a bounded tabletop posture envelope."""
import numpy as np


def constrained_velocity(nominal, task_jacobian, rows, bounds, lower, upper):
    """Preserve task velocity where possible, with joint and posture limits.

    rows @ velocity <= bounds. The caller includes measured body motion in the
    bounds. This limits instantaneous velocity; live telemetry validates height.
    """
    from scipy.optimize import minimize
    v=np.asarray(nominal,dtype=float)
    A=np.asarray(rows,dtype=float);b=np.asarray(bounds,dtype=float)
    lo=np.asarray(lower,dtype=float);hi=np.asarray(upper,dtype=float)
    if np.any(lo>hi):raise RuntimeError('Inconsistent joint velocity bounds')
    start=np.clip(v,lo,hi)
    if np.all(A@start<=b+1e-9):return start
    J=np.asarray(task_jacobian,dtype=float)
    W=J.T@J+.002*np.eye(len(v))
    def objective(x):
        delta=x-v
        return .5*float(delta@W@delta)
    solution=minimize(objective,start,jac=lambda x:W@(x-v),
        bounds=list(zip(lo,hi)),method='SLSQP',
        constraints=[{'type':'ineq','fun':lambda x:b-A@x,'jac':lambda x:-A}],
        options={'ftol':1e-10,'maxiter':60})
    result=np.clip(solution.x,lo,hi)
    if not np.all(np.isfinite(result)) or np.max(A@result-b)>1e-6:
        raise RuntimeError('No feasible velocity within posture and joint limits')
    return result
