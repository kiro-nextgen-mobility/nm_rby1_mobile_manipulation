"""Pure split clocks for coordinated torso height return during arm folding."""
import math
import numpy as np

class TimeScaledCurve:
    """Preserve a checked combined path while respecting its coupled limits."""
    def __init__(self,source,duration,scale,order=0):
        if not math.isfinite(scale) or scale<1. or not math.isfinite(duration) or duration<=0:
            raise ValueError('Finite positive duration and time scale >=1 required')
        self.source=source;self.source_duration=duration;self.scale=scale;self.order=order;self.duration=duration*scale
    def derivative(self,nu=1):return TimeScaledCurve(self.source,self.source_duration,self.scale,self.order+int(nu))
    def __call__(self,times):
        f=self.source if self.order==0 else self.source.derivative(self.order)
        return f(np.asarray(times)/self.scale)/self.scale**self.order


class SplitTorsoCurve:
    """Preserve the exact arm reference while only stretching torso time.

    Torso samples remain on the original coordinated geometric path. Both
    clocks finish at the original endpoints; arm motion never restarts.
    """
    def __init__(self,source,arm_duration,torso_indices,torso_time_scale=1.4,order=0):
        self.source=source;self.arm_duration=float(arm_duration)
        self.torso_indices=np.asarray(torso_indices,int)
        self.torso_time_scale=float(torso_time_scale);self.order=int(order)
        if (not math.isfinite(self.arm_duration) or self.arm_duration<=0 or
                not math.isfinite(self.torso_time_scale) or not 1.<=self.torso_time_scale<=2.):
            raise ValueError('Finite positive duration and torso scale in1..2required')
        if self.order not in(0,1,2):raise ValueError('Derivative order must be0,1or2')
        self.duration=self.arm_duration*self.torso_time_scale

    def derivative(self,nu=1):
        return SplitTorsoCurve(self.source,self.arm_duration,self.torso_indices,
                               self.torso_time_scale,self.order+int(nu))

    def __call__(self,times):
        t=np.asarray(times,float)
        function=self.source if self.order==0 else self.source.derivative(self.order)
        result=np.asarray(function(np.clip(t,0.,self.arm_duration))).copy()
        torso=np.asarray(function(np.clip(t/self.torso_time_scale,0.,self.arm_duration)))
        if self.order:
            result=np.where(((t<0.)|(t>self.arm_duration))[...,None],0.,result)
            torso=np.where(((t<0.)|(t>self.duration))[...,None],0.,torso)/self.torso_time_scale**self.order
        result[...,self.torso_indices]=torso[...,self.torso_indices]
        return result
