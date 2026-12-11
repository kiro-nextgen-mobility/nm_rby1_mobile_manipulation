"""Read-only camera and source-stream readiness; never opens SDK/control streams."""
import argparse,json,time,threading
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,ReliabilityPolicy
from std_msgs.msg import String
from tools.ros_rgbd_input import RosRgbdInput

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera',default='table1')
    parser.add_argument('--frames',type=int,default=3)
    args=parser.parse_args()
    if not 1<=args.frames<=30:parser.error('--frames must be 1..30')
    rclpy.init();node=rclpy.create_node('rby1_startup_stream_check')
    state={'last':None,'source':None,'sim':None,'stable_since':None,'count':0,'max_gap':0.}
    lock=threading.Lock()
    def scene(msg):
        d=json.loads(msg.data);source=float(d['wall_time_unix']);sim=float(d['simulation_time_s']);now=time.monotonic()
        with lock:
            if state['source'] is not None and (source<=state['source'] or sim<=state['sim']):return
            gap=now-state['last'] if state['last'] is not None else 0.
            state['max_gap']=max(state['max_gap'],gap)
            if state['last'] is None or gap>.25:state['stable_since']=now
            state.update(last=now,source=source,sim=sim,count=state['count']+1)
    node.create_subscription(String,'/rby1/sim/scene_state',scene,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    executor=SingleThreadedExecutor();executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    try:
        rows=[]
        with RosRgbdInput(args.camera) as reader:
            for _ in range(args.frames):
                rgb,meta=reader.read()
                rows.append(dict(stamp=[meta['bridge_stamp_sec'],meta['bridge_stamp_nanosec']],
                                 resolution_wh=[rgb.shape[1],rgb.shape[0]],capture_sim_time_s=meta.get('capture_sim_time_s')))
        times=[x['capture_sim_time_s'] for x in rows]
        if any(x is None for x in times) or any(b<=a for a,b in zip(times,times[1:])):
            raise RuntimeError('Camera capture simulation clock is not advancing')
        deadline=time.monotonic()+30
        while True:
            with lock:
                now=time.monotonic()
                ready=state['last'] is not None and now-state['last']<=.25 and now-state['stable_since']>=5.
            if ready:break
            if time.monotonic()>=deadline:raise RuntimeError('Scene stream has not stayed fresh for 5 seconds; wait for simulator startup to settle')
            time.sleep(.05)
        print(json.dumps(dict(passed=True,camera=args.camera,coherent_frames=len(rows),frames=rows,
                              scene_samples=state['count'],scene_stable_window_s=5.,max_observed_scene_gap_s=state['max_gap']),ensure_ascii=False),flush=True)
    finally:
        executor.shutdown();thread.join(timeout=2);node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
