"""Physical outcome QA only. No targets, SDK commands, or simulator writes."""
import numpy as np
from scipy.spatial.transform import Rotation

def evaluate(cavity,can,*,object_attachment):
    point=np.asarray(can['position_world_m'],float);size=np.asarray(can['size_m'],float)
    bounds=np.asarray(cavity['observed_cavity_xy_bounds_m'],float);quaternion=np.asarray(can['orientation_wxyz'],float)
    velocity=np.asarray(can['linear_velocity_m_s'],float)
    if point.shape!=(3,)or size.shape!=(3,)or bounds.shape!=(2,2)or quaternion.shape!=(4,)or velocity.shape!=(3,)or not np.all(np.isfinite(np.r_[point,size,bounds.ravel(),quaternion,velocity]))or np.any(size<=0)or np.any(bounds[1]<=bounds[0]):raise ValueError('Invalid cart outcome geometry')
    # Authored can axis is local Z. A cylinder envelope is orientation-aware;
    # the diagonal of a rotated box invents corners outside a round can.
    axis=Rotation.from_quat(quaternion[[1,2,3,0]]).as_matrix()[:,2]
    radius=float(max(size[:2])/2);half_length=float(size[2]/2)
    extent=half_length*abs(axis)+radius*np.sqrt(np.maximum(0.,1-axis*axis))
    lo=point-extent;hi=point+extent;pixel_margin=.006
    margin=np.minimum(lo[:2]-bounds[0],bounds[1]-hi[:2])
    inside=bool(np.all(margin>=-pixel_margin)and lo[2]>=cavity['observed_floor_height_m']-.01 and hi[2]<cavity['opening_height_world_m']-.06)
    speed=float(np.linalg.norm(velocity));dynamic=can.get('kinematic_enabled')is False
    return dict(passed=inside and speed<.02 and dynamic and object_attachment is False,inside_left_bin=inside,can_dynamic=dynamic,
        position_world_m=point.tolist(),nominal_cylinder_bounds_world_m=[lo.tolist(),hi.tolist()],
        camera_observed_cavity_xy_bounds_m=bounds.tolist(),minimum_xy_envelope_margin_m=float(margin.min()),
        camera_xy_quantization_tolerance_m=pixel_margin,settled_speed_m_s=speed,
        object_attachment=object_attachment,qa_geometry_used_for_targets=False,
        scope='Simulator can pose/orientation only for outcome QA; container region from frozen RGB-D; aim patch is not a physical cavity boundary')
