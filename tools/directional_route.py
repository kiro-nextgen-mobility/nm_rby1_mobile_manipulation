"""Forward arc search with a prescribed final heading and checked map clearance."""
import heapq
import math
import numpy as np

def route(start, yaw, goal, goal_yaw, clear, minimum):
    start=np.asarray(start,float);goal=np.asarray(goal,float)
    def key(p,t):return (round(p[0]/.05),round(p[1]/.05),round(t/(math.pi/36))%72)
    def wrap(t):return math.atan2(math.sin(t),math.cos(t))
    def valid(points):return all(clear(p)>=minimum for p in points)
    serial=0;nodes=[(start,yaw,-1,None)];costs={key(start,yaw):0.};queue=[(float(np.linalg.norm(start-goal)),serial,0,0.)]
    while queue and len(nodes)<180000:
        _,_,idx,cost=heapq.heappop(queue);p,t,parent,_=nodes[idx]
        if cost>costs.get(key(p,t),float('inf'))+1e-9:continue
        dist=float(np.linalg.norm(goal-p))
        if dist<.14 and abs(wrap(t-goal_yaw))<.18:
            # Hermite connector matches both tangents, including final heading.
            u=np.linspace(0,1,31)[:,None];m0=dist*np.array([math.cos(t),math.sin(t)]);m1=dist*np.array([math.cos(goal_yaw),math.sin(goal_yaw)])
            tail=(2*u**3-3*u**2+1)*p+(u**3-2*u**2+u)*m0+(-2*u**3+3*u**2)*goal+(u**3-u**2)*m1
            if valid(tail):
                pieces=[tail]
                while nodes[idx][2]>=0:
                    pieces.append(nodes[idx][3]);idx=nodes[idx][2]
                return np.vstack([start[None,:]]+pieces[::-1]).tolist()
        for curvature in (-2.,-1.,0.,1.,2.):
            s=np.linspace(0,.10,11)
            if curvature:
                theta=t+curvature*s;pts=p+np.column_stack(((np.sin(theta)-math.sin(t))/curvature,(-np.cos(theta)+math.cos(t))/curvature))
            else:pts=p+s[:,None]*np.array([math.cos(t),math.sin(t)])
            if not valid(pts):continue
            q=pts[-1];qt=wrap(t+curvature*.1);k=key(q,qt);nc=cost+.1+.002*abs(curvature)
            if nc>=costs.get(k,float('inf')):continue
            costs[k]=nc;nodes.append((q,qt,idx,pts[1:]));serial+=1
            h=float(np.linalg.norm(q-goal))
            heapq.heappush(queue,(nc+1.15*h,serial,len(nodes)-1,nc))
    raise RuntimeError('No clearance-checked directional approach route found')

def hybrid_route(start,yaw,goal,goal_yaw,clear,minimum):
    """Curved forward/reverse motion; body heading is continuous at gear changes."""
    start=np.asarray(start,float);goal=np.asarray(goal,float)
    def wrap(t):return math.atan2(math.sin(t),math.cos(t))
    def key(p,t,gear):return(round(p[0]/.06),round(p[1]/.06),round(t/(math.pi/24))%48,gear)
    nodes=[(start,yaw,-1,None,1)];costs={key(start,yaw,1):0.};queue=[(float(np.linalg.norm(start-goal)),0,0,0.)];serial=0
    while queue and len(nodes)<250000:
        _,_,idx,cost=heapq.heappop(queue);p,t,parent,_,gear=nodes[idx]
        if cost>costs.get(key(p,t,gear),float('inf'))+1e-9:continue
        distance=float(np.linalg.norm(p-goal))
        if distance<.14 and abs(wrap(t-goal_yaw))<.18 and gear==1:
            u=np.linspace(0,1,31)[:,None];m0=distance*np.array([math.cos(t),math.sin(t)]);m1=distance*np.array([math.cos(goal_yaw),math.sin(goal_yaw)])
            tail=(2*u**3-3*u**2+1)*p+(u**3-2*u**2+u)*m0+(-2*u**3+3*u**2)*goal+(u**3-u**2)*m1
            if all(clear(x)>=minimum for x in tail):
                pieces=[tail];gears=[np.ones(len(tail),int)]
                while nodes[idx][2]>=0:
                    pieces.append(nodes[idx][3]);gears.append(np.full(len(nodes[idx][3]),nodes[idx][4],int));idx=nodes[idx][2]
                return np.vstack([start[None,:]]+pieces[::-1]),np.r_[gears[-1][0],np.concatenate(gears[::-1])]
        for direction in [-1,1]:
            for curvature in [-2.,-1.,0.,1.,2.]:
                s=direction*np.linspace(0,.12,13)
                if curvature:
                    angle=t+curvature*s;pts=p+np.column_stack(((np.sin(angle)-math.sin(t))/curvature,(-np.cos(angle)+math.cos(t))/curvature))
                else:pts=p+s[:,None]*np.array([math.cos(t),math.sin(t)])
                if not all(clear(x)>=minimum for x in pts):continue
                q=pts[-1];qt=wrap(t+curvature*direction*.12);k=key(q,qt,direction);nc=cost+.12*(1.1 if direction<0 else 1.)+.002*abs(curvature)+(.3 if gear!=direction else 0.)
                if nc>=costs.get(k,float('inf')):continue
                costs[k]=nc;nodes.append((q,qt,idx,pts[1:],direction));serial+=1;heapq.heappush(queue,(nc+1.1*float(np.linalg.norm(q-goal)),serial,len(nodes)-1,nc))
    raise RuntimeError('No clearance-checked forward/reverse route found')
