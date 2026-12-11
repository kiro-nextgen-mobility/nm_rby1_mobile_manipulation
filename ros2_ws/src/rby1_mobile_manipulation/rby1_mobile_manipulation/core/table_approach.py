"""Known-table approach: raise outside the edge before reaching over the top.

This is a bounded geometric task policy, not a general obstacle planner.
"""
import itertools
import numpy as np


def segment_hits_box(a, b, lower, upper):
    """Closed segment against an axis aligned box, including parallel segments."""
    a, b, lower, upper = map(np.asarray, (a, b, lower, upper))
    lo, hi = 0., 1.
    for i in range(3):
        d = b[i] - a[i]
        if abs(d) < 1e-12:
            if a[i] < lower[i] or a[i] > upper[i]:
                return False
        else:
            t = sorted(((lower[i] - a[i]) / d, (upper[i] - a[i]) / d))
            lo, hi = max(lo, t[0]), min(hi, t[1])
            if lo > hi:
                return False
    return True


class TableApproach:
    def __init__(self, config):
        self.center = np.asarray(config['center_world_m'], dtype=float)
        self.half = np.asarray(config['half_size_m'], dtype=float)
        if self.center.shape != (3,) or self.half.shape != (3,) or not np.all(np.isfinite(np.r_[self.center,self.half])) or np.any(self.half <= 0):
            raise ValueError('Finite table center and positive half sizes required')
        self.top = self.center[2] + self.half[2]
        self.start = float(config.get('prepare_distance_m', 1.65))
        self.clearance = float(config.get('hand_clearance_m', .05))
        self.lift_margin = float(config.get('lift_margin_m', .025))
        bounds=np.asarray(config.get('hand_bounds_tcp_m',[[-.075,-.045,-.22],[.075,.045,.025]]),dtype=float)
        if bounds.shape!=(2,3) or not np.all(np.isfinite(bounds)) or np.any(bounds[0]>=bounds[1]):
            raise ValueError('Finite ordered open-hand bounds required')
        self.hand_corners=np.asarray(list(itertools.product(*zip(*bounds))))
        if not .03<=self.clearance<=.10 or not .005<=self.lift_margin<=.05:
            raise ValueError('Hand clearance or lift margin outside bounded tabletop policy')
        self.terminal_radius=float(config.get('terminal_distance_m',.61))+.015
        self.reach_progress=0.
        self.raised = False
        self.weight = 0.
        self.scale = 1.
        self.phase = 'TRAVEL'

    def update(self, base, tcp, goal, arm_points):
        rho = float(np.linalg.norm(np.asarray(goal)[:2] - base[:2,3]))
        self.weight = float(np.clip((self.start-rho)/.20, 0., 1.))
        self.hand_world=self.hand_corners@tcp[:3,:3].T+tcp[:3,3]
        self.hand_clearance=float(self.hand_world[:,2].min()-self.top)
        extent=float(tcp[2,3]-self.hand_world[:,2].min())
        self.required_tcp_z=self.top+self.clearance+max(0.,extent)
        preparation_z=max(self.required_tcp_z+.01,min(float(goal[2]),self.required_tcp_z+self.lift_margin))
        if not self.raised and self.hand_clearance >= self.clearance:
            self.raised = True
            self.raise_distance=rho
            self.raise_height=preparation_z
        # Retain height if tracking lags; do not drive a low hand into the edge.
        low = [p for p in arm_points if p[2] < self.top + .075]
        low += [p for p in self.hand_world if p[2] < self.top + self.clearance]
        gaps = [np.linalg.norm(np.maximum(np.abs(p[:2]-self.center[:2])-self.half[:2],0.)) for p in low]
        gap = min(gaps, default=1.)
        self.scale = float(np.clip((gap-.15)/.25,0.,1.))
        if not self.raised:
            self.scale = min(self.scale,float(np.clip((rho-1.0)/.45,0.,1.)))
        self.phase = 'TRAVEL' if self.weight == 0 else 'REACH_ABOVE_TABLE' if self.raised else 'RAISE_OUTSIDE_TABLE'
        if not self.raised:
            target = (base @ np.array([.40,-.30,0.,1.]))[:3]
            target[2] = preparation_z
        else:
            progress=float(np.clip((self.raise_distance-rho)/max(.05,self.raise_distance-self.terminal_radius),0.,1.))
            self.reach_progress=progress*progress*(3-2*progress)
            local_goal=(np.linalg.inv(base)@np.r_[goal,1.])[:3]
            endpoint=local_goal[:2]*min(1.,self.terminal_radius/max(rho,1e-9))
            xy=(1-self.reach_progress)*np.array([.40,-.30])+self.reach_progress*endpoint
            target=(base@np.r_[xy,0.,1.])[:3]
            target[2]=max(self.required_tcp_z+.01,(1-self.reach_progress)*self.raise_height+self.reach_progress*float(goal[2]))
        self.target = target
        self.low_link_edge_gap = float(gap)
        lo,hi=self.hand_world.min(0),self.hand_world.max(0)
        self.hand_over_table=bool(np.all(hi[:2]>=self.center[:2]-self.half[:2]) and np.all(lo[:2]<=self.center[:2]+self.half[:2]))

    def collides(self, points, radius=.065):
        lower = self.center-self.half-radius
        upper = self.center+self.half+radius
        return any(segment_hits_box(a,b,lower,upper) for a,b in zip(points,points[1:]))
