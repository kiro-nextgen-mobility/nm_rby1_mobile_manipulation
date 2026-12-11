"""Read-only ROS visualization bridge; never publishes robot commands."""
import argparse,json,math,time
from copy import deepcopy
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
from tools.usv_global_path import MAP,MAP_CONFIG,RES,ORIGIN
from tools.scene import snapshot
from tools.path_display import display_path,oriented_footprint,axle_reference,dashed_segments
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid,Path as RosPath
from geometry_msgs.msg import PoseStamped,TransformStamped,Point
from visualization_msgs.msg import Marker,MarkerArray
from tf2_ros import TransformBroadcaster
from rby1_mobile_manipulation.runtime import atomic_json

class Bridge(Node):
 def __init__(self,path_file):
  super().__init__('rby1_global_visualization');self.path_file=path_file
  navigation=json.loads((CONFIG_DIR/'base_navigation.json').read_text());self.axle_offset=np.array(navigation['drive_axle_offset_base_m']);self.base_bounds=navigation['base_footprint_bounds_m']
  qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
  self.inflation_pub=self.create_publisher(OccupancyGrid,'/global_path/inflation',qos)
  self.nav2_costmap=None;self.nav2_costmap_receipt=None;self.inflation_source='waiting';self.route_geometry=None
  self.create_subscription(OccupancyGrid,'/nav2_transfer/global_costmap/costmap',self.nav2_grid,qos)
  self.recorded_pub=self.create_publisher(RosPath,'/rby1_navigation/recorded_path',qos)
  self.map_pub=self.create_publisher(OccupancyGrid,'/map',qos);self.path_pub=self.create_publisher(RosPath,'/global_path',qos);self.marker_pub=self.create_publisher(MarkerArray,'/rby1_navigation/markers',qos);self.trail_pub=self.create_publisher(RosPath,'/rby1_navigation/actual_path',qos);self.tf=TransformBroadcaster(self);self.trail=RosPath();self.last_sim=None;self.last_path=None;self.trail.header.frame_id='map'
  a=np.array(Image.open(MAP/MAP_CONFIG['image']).convert('L'));grid=OccupancyGrid();grid.header.frame_id='map';grid.info.resolution=RES;grid.info.width=a.shape[1];grid.info.height=a.shape[0];grid.info.origin.position.x=float(ORIGIN[0]);grid.info.origin.position.y=float(ORIGIN[1]);grid.info.origin.orientation.w=1.;grid.data=np.flipud(np.where(a==254,0,np.where(a==0,100,-1))).astype(np.int8).ravel().tolist();self.grid=grid
  import copy
  self.inflation=copy.deepcopy(grid);self.clearance=distance_transform_edt(a==254)*RES;self.original_image=a
  self.recorded=RosPath();self.recorded.header.frame_id='map'
  history=PROJECT_ROOT/'verification/usv_global_20261023/navigation_history.jsonl'
  new_history=PROJECT_ROOT/'verification/frozen_blend_20261023/global_handoff_trial1/motion.jsonl'
  manifest=RUNTIME_DIR/'frozen_blend_service.json'
  if manifest.exists():
   candidate=Path(json.loads(manifest.read_text())['output'])
   if (candidate/'result.json').exists() and json.loads((candidate/'result.json').read_text()).get('passed'):new_history=candidate/'motion.jsonl'
  success=new_history.parent/'result.json'
  if success.exists() and json.loads(success.read_text()).get('passed'):history=new_history
  transfer_status=RUNTIME_DIR/'table_transfer/status.json'
  if transfer_status.exists():
   transfer=PROJECT_ROOT/'verification/table_transfer_20261027/compact_run3'
   history=transfer/'history.jsonl' if (transfer/'result.json').exists() and json.loads((transfer/'result.json').read_text()).get('passed') else PROJECT_ROOT/'verification/table_transfer_20261027/run2/history.jsonl'
  if history.exists():
   for line in history.read_text().splitlines():
    r=json.loads(line);xy=r.get('axle_xy_world',r.get('xy_world',r.get('base_xy_m')));p=PoseStamped();p.header.frame_id='map';p.pose.position.x=xy[0];p.pose.position.y=xy[1];p.pose.position.z=.045;p.pose.orientation.w=1.;self.recorded.poses.append(p)
  self.create_timer(.1,self.update);self.create_timer(1.,self.static)
 def nav2_grid(self,message):
  if message.header.frame_id=='map' and 0<len(message.data)<=1000000:
   self.nav2_costmap=message;self.nav2_costmap_receipt=time.monotonic()
 def static(self):
  stamp=self.get_clock().now().to_msg();self.grid.header.stamp=stamp;self.map_pub.publish(self.grid);self.recorded.header.stamp=stamp;self.recorded_pub.publish(self.recorded)
  try:
   d=json.loads(self.path_file.read_text())
   if not d.get('success'):return
   msg=RosPath();msg.header.frame_id='map';msg.header.stamp=stamp
   for x,y in d['waypoints_world']:
    p=PoseStamped();p.header=msg.header;p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.position.z=.03;p.pose.orientation.w=1.;msg.poses.append(p)
   self.path_pub.publish(msg);self.last_path=d;self.route_geometry=display_path(d)
   if d.get('source_backend')=='nav2':
    if self.nav2_costmap is not None and time.monotonic()-self.nav2_costmap_receipt<3.:
     self.inflation_pub.publish(self.nav2_costmap);self.inflation_source='Nav2 global costmap (actual subscribed grid)'
    else:
     empty=deepcopy(self.grid);empty.header.stamp=stamp;empty.data=[-1]*len(empty.data);self.inflation_pub.publish(empty);self.inflation_source='Nav2 costmap unavailable/stale; no USV substitution'
    return
   nav=Path(d.get('navigation_image',str(RUNTIME_DIR/'usv_global/navigation.png')))
   if not nav.exists():return
   values=np.array(Image.open(nav).convert('L'));cost=np.where(self.original_image==0,100,np.where(values==0,99,np.where(values==255,0,np.maximum(1,np.rint((255-values.astype(float))*98/254)))))
   cost[self.original_image==205]=-1;self.inflation_source='USV navigationMap; 99 hard inflation, 100 authored occupancy'
   self.inflation.header.stamp=stamp;self.inflation.data=np.flipud(cost).astype(np.int8).ravel().tolist();self.inflation_pub.publish(self.inflation)
  except (OSError,ValueError,KeyError) as e:self.get_logger().warning(str(e))
 def path_markers(self,header):
  markers=[];geometry=self.route_geometry
  for index,kind in enumerate(('nav2_global_plan','nav2_approach_continuation','whole_body_dock_preview','global_plan','unsegmented_plan')):
   marker=Marker();marker.header=header;marker.ns='controller_path_sections';marker.id=10+index;marker.pose.orientation.w=1.;marker.scale.x=.035
   segment=next((s for s in (geometry or {}).get('segments',[]) if s['kind']==kind),None)
   if segment is None:marker.action=Marker.DELETE;markers.append(marker);continue
   color=segment['color'].lstrip('#');marker.color.r=int(color[:2],16)/255.;marker.color.g=int(color[2:4],16)/255.;marker.color.b=int(color[4:6],16)/255.;marker.color.a=1.
   marker.type=Marker.LINE_LIST if segment['dashed'] else Marker.LINE_STRIP
   pairs=dashed_segments(segment['points']) if segment['dashed'] else [segment['points']]
   for pair in pairs:
    for x,y in pair:marker.points.append(Point(x=float(x),y=float(y),z=.055))
   markers.append(marker)
  gate=Marker();gate.header=header;gate.ns='handoff_gate';gate.id=20;gate.type=Marker.LINE_STRIP;gate.pose.orientation.w=1.;gate.scale.x=.035;gate.color.r=.73;gate.color.g=.64;gate.color.b=1.;gate.color.a=1.
  pose=(geometry or {}).get('gate')
  if pose is None:gate.action=Marker.DELETE
  else:
   for side in (-1,1):gate.points.append(Point(x=float(pose[0]-side*.4*math.sin(pose[2])),y=float(pose[1]+side*.4*math.cos(pose[2])),z=.065))
  markers.append(gate)
  return markers
 def update(self):
  try:
   scene=snapshot()
   if self.last_sim is not None and scene['simulation_time_s']<self.last_sim:self.trail.poses=[]
   self.last_sim=scene['simulation_time_s'];b=np.array(scene['world_transforms']['base']);yaw=math.atan2(b[1,0],b[0,0]);stamp=self.get_clock().now().to_msg();qz=math.sin(yaw/2);qw=math.cos(yaw/2)
   t=TransformStamped();t.header.frame_id='map';t.header.stamp=stamp;t.child_frame_id='rby1_base';t.transform.translation.x=float(b[0,3]);t.transform.translation.y=float(b[1,3]);t.transform.rotation.z=qz;t.transform.rotation.w=qw;self.tf.sendTransform(t)
   p=PoseStamped();p.header=t.header;p.pose.position.x=float(b[0,3]);p.pose.position.y=float(b[1,3]);p.pose.position.z=.04;p.pose.orientation.z=qz;p.pose.orientation.w=qw
   import copy
   tracked=copy.deepcopy(p);tracked_xy=b[:2,3]+b[:2,:2]@self.axle_offset;tracked.pose.position.x=float(tracked_xy[0]);tracked.pose.position.y=float(tracked_xy[1])
   if not self.trail.poses or math.hypot(tracked.pose.position.x-self.trail.poses[-1].pose.position.x,tracked.pose.position.y-self.trail.poses[-1].pose.position.y)>.015:self.trail.poses.append(tracked);self.trail.poses=self.trail.poses[-10000:]
   self.trail.header.stamp=stamp;self.trail_pub.publish(self.trail)
   arrow=Marker();arrow.header=t.header;arrow.ns='robot_heading';arrow.id=0;arrow.type=Marker.ARROW;arrow.action=Marker.ADD;arrow.pose=p.pose;arrow.scale.x=.5;arrow.scale.y=.12;arrow.scale.z=.12;arrow.color.g=1.;arrow.color.a=1.
   footprint=Marker();footprint.header=t.header;footprint.ns='planning_clearance';footprint.id=1;footprint.action=Marker.DELETE
   center=b[:2,3]+b[:2,:2]@self.axle_offset
   actual=Marker();actual.header=t.header;actual.ns='actual_base_footprint';actual.id=2;actual.type=Marker.LINE_STRIP;actual.pose.orientation.w=1.;actual.scale.x=.018;actual.color.b=1.;actual.color.g=.6;actual.color.a=1.
   for world in oriented_footprint((b[0,3],b[1,3],yaw),self.base_bounds):actual.points.append(Point(x=float(world[0]),y=float(world[1]),z=.035))
   reference=Marker();reference.header=t.header;reference.ns='base_to_axle_reference';reference.id=3;reference.type=Marker.LINE_STRIP;reference.pose.orientation.w=1.;reference.scale.x=.018;reference.color.r=.33;reference.color.g=.86;reference.color.b=.93;reference.color.a=1.
   for xy in (b[:2,3],center):reference.points.append(Point(x=float(xy[0]),y=float(xy[1]),z=.07))
   axle=Marker();axle.header=t.header;axle.ns='drive_axle';axle.id=4;axle.type=Marker.SPHERE;axle.pose.orientation.w=1.;axle.pose.position=Point(x=float(center[0]),y=float(center[1]),z=.07);axle.scale.x=axle.scale.y=axle.scale.z=.07;axle.color=reference.color
   legend=Marker();legend.header=t.header;legend.ns='display_legend';legend.id=30;legend.type=Marker.TEXT_VIEW_FACING;legend.pose.orientation.w=1.;legend.pose.position=Point(x=3.5,y=-4.6,z=.08);legend.scale.z=.16;legend.color.r=legend.color.g=legend.color.b=legend.color.a=1.
   legend.text='CYAN plan | PURPLE pre-gate continuation | GREEN DASH blend preview (not Nav2 execution)\nAMBER actual axle trace | rectangle: base footprint | dot: drive axle | 99 inscribed / 100 lethal\n'+self.inflation_source
   self.marker_pub.publish(MarkerArray(markers=[arrow,footprint,actual,reference,axle,legend]+self.path_markers(t.header)));atomic_json(RUNTIME_DIR/'global_rviz/status.json',dict(wall_time_unix=time.time(),base_xy=b[:2,3].tolist(),axle_xy=center.tolist(),planning_circle_displayed=False,path_section_source=(self.route_geometry or {}).get('source'),map_subscribers=self.map_pub.get_subscription_count(),path_subscribers=self.path_pub.get_subscription_count(),marker_subscribers=self.marker_pub.get_subscription_count(),inflation_subscribers=self.inflation_pub.get_subscription_count(),inflation_source=self.inflation_source,read_only=True))
  except Exception as e:
   self.get_logger().warning('Scene unavailable; no fresh robot transform: '+str(e))

def main():
 p=argparse.ArgumentParser();p.add_argument('--path',type=Path,default=RUNTIME_DIR/'usv_global/navigation_path.json');a=p.parse_args();(RUNTIME_DIR/'global_rviz').mkdir(exist_ok=True)
 rclpy.init();node=Bridge(a.path)
 try:rclpy.spin(node)
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
