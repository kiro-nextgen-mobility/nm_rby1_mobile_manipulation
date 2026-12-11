"""C1 joint interpolation through bounded waypoints, at rest at phase ends."""
import numpy as np
from scipy.interpolate import PchipInterpolator,CubicHermiteSpline

def continuous_joint_path(times,positions):
 times=np.asarray(times,dtype=float);positions=np.asarray(positions,dtype=float)
 slopes=PchipInterpolator(times,positions,axis=0).derivative()(times)
 slopes[0]=0.;slopes[-1]=0.
 return CubicHermiteSpline(times,positions,slopes,axis=0)
