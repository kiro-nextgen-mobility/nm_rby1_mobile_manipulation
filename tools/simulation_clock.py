"""Bounded continuous simulation clock between fresh native pose snapshots."""
import threading
import numpy as np

class SimulationClock:
 def __init__(self,simulation_time,publish_wall_time):
  self.lock=threading.Lock();self.sim=float(simulation_time);self.wall=float(publish_wall_time);self.rate=.5;self.emitted=self.sim
 def observe(self,simulation_time,publish_wall_time):
  with self.lock:
   if simulation_time<=self.sim:return
   dt=publish_wall_time-self.wall
   if dt>0:self.rate=.7*self.rate+.3*float(np.clip((simulation_time-self.sim)/dt,.05,1.2))
   self.sim=float(simulation_time);self.wall=float(publish_wall_time)
 def now(self,wall_time):
  with self.lock:
   estimate=self.sim+min(.05,max(0.,wall_time-self.wall)*self.rate)
   self.emitted=max(self.emitted,estimate)
   return self.emitted

class SmoothSimulationClock:
 """Phase-continuous observer: fresh frames correct rate rather than jump time."""
 def __init__(self,simulation_time,publish_wall_time):
  self.lock=threading.Lock();self.sim=float(simulation_time);self.wall=float(publish_wall_time);self.last_wall=self.wall;self.rate=.5;self.speed=.5;self.emitted=self.sim
 def observe(self,simulation_time,publish_wall_time):
  with self.lock:
   if simulation_time<=self.sim or publish_wall_time<=self.wall:return
   observed=float(np.clip((simulation_time-self.sim)/(publish_wall_time-self.wall),.05,1.2));self.rate=.9*self.rate+.1*observed;self.sim=float(simulation_time);self.wall=float(publish_wall_time)
 def now(self,wall_time):
  with self.lock:
   if wall_time<=self.last_wall:return self.emitted
   dt=min(.2,wall_time-self.last_wall);self.last_wall=wall_time;age=max(0.,wall_time-self.wall);target=self.sim+min(.05,age*self.rate);desired=float(np.clip(self.rate+2*(target-self.emitted),.05,1.2));self.speed+=float(np.clip(desired-self.speed,-.5*dt,.5*dt));self.emitted=max(self.emitted,min(self.sim+.05,self.emitted+self.speed*dt));return self.emitted
