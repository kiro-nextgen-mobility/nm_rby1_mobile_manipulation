"""Frame geometry independent of ROS and SDK transport."""
import numpy as np

def limit_norm(v,maximum):
    return v*min(1.,maximum/max(float(np.linalg.norm(v)),1e-12))

def rotation_log(R):
    v=np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])*.5
    sine=float(np.linalg.norm(v));cosine=float(np.clip((np.trace(R)-1)/2,-1,1))
    if sine<1e-8:
        if cosine>0:return v
        # At pi the skew part vanishes, but the orientation error is not zero.
        values,vectors=np.linalg.eigh((R+R.T)*.5)
        axis=vectors[:,int(np.argmax(values))]
        if axis[int(np.argmax(np.abs(axis)))]<0:axis=-axis
        return np.pi*axis
    return v*(np.arctan2(sine,cosine)/sine)

