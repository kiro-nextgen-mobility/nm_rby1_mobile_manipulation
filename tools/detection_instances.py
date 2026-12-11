"""Conservative, same-frame RGB-D cylinder duplicate observations only.

No temporal tracking, simulator truth or confidence-only instance selection.
Representatives retain their original measured geometry without averaging.
"""
import math
import numpy as np


def _geometry(row):
    fit=row.get('cylinder_geometry',{})
    if not fit.get('ok') or not str(row.get('label','')).endswith(' can'):
        return None
    try:
        bbox=np.asarray(row['bbox_xyxy_px'],float)
        center=np.asarray(fit['center_world_m'],float)
        axis=np.asarray(fit['axis_world'],float)
        radius=float(fit['radius_m']);length=float(fit['observed_length_m'])
        stamp=float(row['frame_time_unix'])
    except (KeyError,TypeError,ValueError):return None
    if (bbox.shape!=(4,) or center.shape!=(3,) or axis.shape!=(3,) or
        not np.all(np.isfinite(np.r_[bbox,center,axis,radius,length,stamp])) or
        np.any(bbox[2:]<=bbox[:2]) or radius<=0 or length<=0 or
        not .9<=np.linalg.norm(axis)<=1.1 or not row.get('camera_id')):
        return None
    return bbox,center,axis/np.linalg.norm(axis),radius,length,stamp


def same_cylinder_observation(first,second):
    """Return evidence only when all independent identity gates agree."""
    a=_geometry(first);b=_geometry(second)
    if a is None or b is None:return None
    if (first['label']!=second['label'] or first['camera_id']!=second['camera_id'] or
        first.get('camera_path')!=second.get('camera_path') or a[5]!=b[5]):
        return None
    left=np.maximum(a[0][:2],b[0][:2]);right=np.minimum(a[0][2:],b[0][2:])
    intersection=float(np.prod(np.maximum(0.,right-left)))
    area_a=float(np.prod(a[0][2:]-a[0][:2]));area_b=float(np.prod(b[0][2:]-b[0][:2]))
    iou=intersection/(area_a+area_b-intersection)
    containment=intersection/min(area_a,area_b)
    center=float(np.linalg.norm(a[1]-b[1]))
    angle=math.degrees(math.acos(float(np.clip(abs(a[2]@b[2]),0.,1.))))
    radius=abs(a[3]-b[3]);length=abs(a[4]-b[4])
    if not ((iou>=.70 or (iou>=.50 and containment>=.98)) and
            center<=.003 and angle<=3. and radius<=.001 and length<=.005):
        return None
    return dict(bbox_iou=iou,bbox_smaller_containment=containment,
        center_distance_m=center,axis_difference_deg=angle,
        radius_difference_m=radius,observed_length_difference_m=length)


def _rank(item):
    index,row=item
    value=row.get('confidence')
    confidence=float(value) if isinstance(value,(int,float)) and math.isfinite(value) else -1.
    return -confidence,index


def deduplicate_fitted_cylinders(rows):
    """Complete-link clusters avoid merging distinct objects through a chain.

    Confidence chooses a representative only after identity is established;
    unproved observations remain separate for the existing ambiguity guard.
    """
    clusters=[]
    for index,row in sorted(enumerate(rows),key=_rank):
        compatible=[group for group in clusters if all(
            same_cylinder_observation(row,rows[member]) is not None for member in group)]
        if len(compatible)==1:compatible[0].append(index)
        else:clusters.append([index])
    representatives={group[0] for group in clusters}
    kept=[row for index,row in enumerate(rows) if index in representatives]
    evidence=[dict(representative_index=group[0],member_indices=group,
        representative_selection='Highest model confidence within a proven same-instance cluster; measured geometry unchanged',
        suppressed_observations=[rows[index] for index in group[1:]],
        pair_evidence=[dict(indices=[a,b],**same_cylinder_observation(rows[a],rows[b]))
            for offset,a in enumerate(group) for b in group[offset+1:]])
        for group in clusters if len(group)>1]
    return kept,evidence
