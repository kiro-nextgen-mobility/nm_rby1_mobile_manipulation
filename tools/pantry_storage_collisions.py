"""Board colliders for the fixed NVIDIA SM_BookcaseA mesh, with open cubbies.

Local dimensions below are measured from the original mesh vertices in metres.
They are transformed by the same placement matrix as its visible asset.
"""
import numpy as np
from pxr import UsdGeom

def add_storage_boards(stage,shelf,proxy):
    transform=np.array(UsdGeom.Xformable(shelf).ComputeLocalToWorldTransform(0)).T
    def bounds(lo,hi):
        lo=np.array(lo);hi=np.array(hi);c=transform@np.r_[(lo+hi)/2,1.];size=np.abs(transform[:3,:3])@(hi-lo)
        return c[:3],size
    def board(name,lo,hi):
        center,size=bounds(lo,hi);proxy('Storage_'+name,center.tolist(),size.tolist())
    board('Back',[-.2000,-.92,.02],[-.1896,.92,2.20])
    for i,(a,b) in enumerate([(-.92,-.882),(-.318,-.282),(.282,.318),(.882,.92)]):
        board('Vertical'+str(i),[-.20,a,.02],[.20,b,2.20])
    for i,(a,b) in enumerate([(0,.038),(.9389,.9569),(1.2131,1.2631),(1.5194,1.5694),(1.8257,1.8757),(2.182,2.22)]):
        board('Horizontal'+str(i),[-.20,-.92,a],[.20,.92,b])
    # Lower three cabinet doors remain closed; upper twelve cubbies are open.
    board('LowerDoors',[.20,-.90,.02],[.218,.90,.9569])
    spaces=[]
    for col,(a,b) in enumerate([(-.882,-.318),(-.282,.282),(.318,.882)]):
        for row,(z0,z1) in enumerate([(.9569,1.2131),(1.2631,1.5194),(1.5694,1.8257),(1.8757,2.182)]):
            # Leave small visual-edge tolerances and an opening at the front (+local X).
            center,size=bounds([-.184,a+.006,z0+.006],[.198,b-.006,z1-.006])
            spaces.append({'id':f'storage_c{col}_r{row}','center_xyz_m':center.tolist(),'clear_size_m':size.tolist(),'support_surface_z_m':float((transform@np.array([0.,(a+b)/2,z0,1.]))[2]),'scope':'Geometric free volume between board proxies; physical placement not yet tested'})
    return spaces
