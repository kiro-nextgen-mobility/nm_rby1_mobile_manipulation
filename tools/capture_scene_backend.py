"""On-demand existing perception backends. No SDK connection or motion imports."""
import argparse
from hashlib import sha256
import json,os
from pathlib import Path
from types import SimpleNamespace

def capture(request,out):
    from tools.context import PROJECT_ROOT
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
    cameras=request['camera_ids'];metadata={};artifacts={}
    tables=[c for c in cameras if c in ('table1','table2')]
    # Keep the destination rim observation current while can inference runs.
    # Both use the original per-camera capture timestamps; no clock rewriting.
    basket_pool=basket_future=finish=None
    if tables and 'sink' in cameras:
        from concurrent.futures import ThreadPoolExecutor
        from threading import Event
        from tools.weekend_perception import observe_sink_basket
        finish=Event();basket_pool=ThreadPoolExecutor(max_workers=1)
        basket_future=basket_pool.submit(observe_sink_basket,out/'sink',request['min_frames'],finish)
    if tables:
        from tools.two_camera_detection import run
        # A sink destination is fitted by its own camera. On the source
        # table run the can head; nearby colored boxes retain the existing
        # depth/rim geometric fallback and its unchanged acceptance criteria.
        separate_destination='sink' in cameras
        args=SimpleNamespace(output=out/'tables',ros_cameras=tables,ros_table1=False,
          pick_label=request.get('pick_label') or 'red can',place_label=(request.get('pick_label') or 'red can') if separate_destination else request.get('place_label') or 'yellow box',
          include_box_context=not separate_destination,no_debug_images=True,semantic_db=False,max_updates=request['min_frames'],
          device='cpu',confidence=.15,command='')
        try:run(args)
        finally:
            if finish is not None:finish.set()
        rows=[json.loads(x) for x in (out/'tables/history.jsonl').read_text().splitlines()]
        artifacts['tables']='tables/history.jsonl'
        for camera in rows[-1]['cameras']:metadata[camera['camera_id']]=camera
    if 'cart' in cameras:
        from tools.cart_perception import observe
        frozen=observe(out/'cart',updates=request['min_frames'])
        artifacts['cart']='cart/frozen.json';metadata['cart']=frozen['camera_metadata']
    if 'sink' in cameras:
        from tools.weekend_perception import observe_sink
        if basket_future is not None:
            try:frozen=basket_future.result(timeout=10.)
            finally:basket_pool.shutdown(wait=True)
        else:frozen=observe_sink(out/'sink',updates=request['min_frames'])
        artifacts['sink']='sink/frozen.json'
        row=json.loads((out/'sink/history.jsonl').read_text().splitlines()[-1])
        metadata['sink']=row['camera_metadata']
    manifest=dict(schema='rby1/perception_capture/v1',request=request,artifacts=artifacts,metadata=metadata,
      uses_simulator_object_poses_for_targets=False,files={str(f.relative_to(out)):sha256(f.read_bytes()).hexdigest()
       for f in out.rglob('*') if f.is_file() and f.suffix in ('.json','.jsonl')})
    pending=out/'capture.pending';pending.write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    os.replace(pending,out/'capture.json')
    return manifest

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('request',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();capture(json.loads(a.request.read_text()),a.output)
