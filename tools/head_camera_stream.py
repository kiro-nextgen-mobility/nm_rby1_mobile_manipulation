"""Read coherent latest RGB-D frames directly from host-shared RAM."""
import mmap,os,struct,json,time,argparse,subprocess
from pathlib import Path
import numpy as np
from tools.context import SIMULATOR_CONTAINER,PROJECT_ROOT
HEADER=4096
class HeadRGBDReader:
    def __init__(self,path='/dev/shm/rby1_head_rgbd_v1'):
        self.fd=os.open(path,os.O_RDONLY);self.buffer=mmap.mmap(self.fd,0,access=mmap.ACCESS_READ);self.last_sequence=None
    def close(self):self.buffer.close();os.close(self.fd)
    def latest(self):
        for _ in range(3):
            seq=struct.unpack_from('<Q',self.buffer,0)[0]
            if not seq or seq%2 or seq==self.last_sequence:return None
            n=struct.unpack_from('<I',self.buffer,8)[0]
            if not 0<n<HEADER-16:return None
            try:meta=json.loads(self.buffer[16:16+n])
            except (ValueError,UnicodeDecodeError):continue
            shape=meta['rgb_shape'];dshape=meta['depth_shape'];nr=int(np.prod(shape));nd=int(np.prod(dshape));t=time.perf_counter()
            rgb=np.frombuffer(self.buffer,dtype=np.uint8,count=nr,offset=HEADER).reshape(shape).copy();depth=np.frombuffer(self.buffer,dtype=np.float32,count=nd,offset=HEADER+nr).reshape(dshape).copy()
            if seq!=struct.unpack_from('<Q',self.buffer,0)[0]:continue
            self.last_sequence=seq;meta['consumer_wall_time_s']=time.time();meta['shared_memory_copy_ms']=(time.perf_counter()-t)*1000
            if time.time()-meta['publish_wall_time_s']>2:return None
            return rgb,depth,meta
        return None

def set_rate(rate):
    if rate!=30:raise ValueError('Only 30-Hz startup configuration is verified; rate changes require a fresh render product.')
    command="import sys,os;from pathlib import Path;p=Path('/tmp/rby1_head_rgbd_control.json');p.with_suffix('.tmp').write_text(sys.stdin.read());os.replace(p.with_suffix('.tmp'),p)"
    subprocess.run(['docker','exec','-i',SIMULATOR_CONTAINER,'/isaac-sim/kit/python/bin/python3','-c',command],input=json.dumps({'tick_rate_hz':rate}),text=True,check=True)

def benchmark(rate,seconds=15):
    set_rate(rate);time.sleep(4);reader=HeadRGBDReader();records=[];end=time.monotonic()+seconds
    try:
        while time.monotonic()<end:
            frame=reader.latest()
            if frame is not None:records.append(frame[2])
            time.sleep(.001)
    finally:reader.close()
    if len(records)<2:raise RuntimeError('Insufficient unique camera frames')
    first,last=records[0],records[-1];elapsed=last['consumer_wall_time_s']-first['consumer_wall_time_s'];sim=last['capture_sim_time_s']-first['capture_sim_time_s'];latencies=[1000*(r['consumer_wall_time_s']-r['source_system_time_s']) for r in records if r['frame_age_at_publish_ms'] is not None];intervals=np.diff([r['consumer_wall_time_s'] for r in records])*1000
    return {'configured_hz':rate,'sampled_unique_frames':len(records),'duration_wall_s':elapsed,'wall_fps':(len(records)-1)/elapsed,'sim_fps':(len(records)-1)/sim if sim>0 else None,'rtf':sim/elapsed,'new_frame_interval_p50_ms':float(np.percentile(intervals,50)),'new_frame_interval_p95_ms':float(np.percentile(intervals,95)),'source_to_consumer_p50_ms':float(np.percentile(latencies,50)) if latencies else None,'source_to_consumer_p95_ms':float(np.percentile(latencies,95)) if latencies else None,'shm_copy_p95_ms':float(np.percentile([r['shared_memory_copy_ms'] for r in records],95)),'readback_p95_ms':float(np.percentile([r['get_data_ms']+r['gpu_to_cpu_ms'] for r in records],95)),'records':records}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--rates',nargs='+',type=int,default=[30],choices=[30]);p.add_argument('--seconds',type=float,default=15);args=p.parse_args();reports=[]
    try:
        for rate in args.rates:
            result=benchmark(rate,args.seconds);reports.append(result);print(json.dumps({k:v for k,v in result.items() if k!='records'}),flush=True)
    finally:set_rate(30)
    out=PROJECT_ROOT/'verification/head_camera_stream_20261021.json';out.write_text(json.dumps({'resolution_wh':[640,480],'reports':reports,'persisted_default_hz':30,'frame_source':'Camera-specific render-complete events and ReferenceTime; duplicate references rejected','latency_scope':'SimulationManager system time at source reference to host consumer, including rendering/readback/polling/shared-memory transport. Detector and SDK head commands excluded.','notes':'Simulation-time rates and wall-time rates differ when simulation RTF is below 1. No continuous image file writes.'},indent=2))
if __name__=='__main__':main()
