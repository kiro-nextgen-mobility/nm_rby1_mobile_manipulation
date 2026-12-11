"""Record the real Isaac viewport while running the physical tabletop pick validation."""
import argparse,json,subprocess,sys,time
from pathlib import Path
from tools.context import PROJECT_ROOT,RUNTIME_DIR
from tools.recording.capture_sim_window import window_size


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--lift',type=float,default=.1);parser.add_argument('--stationary-before-close',action='store_true');parser.add_argument('--no-table-contact',action='store_true');parser.add_argument('--case-label',default='');args=parser.parse_args()
    output=Path.home()/'Downloads'/'RBY1';output.mkdir(parents=True,exist_ok=True)
    stamp=time.strftime('%Y%m%d_%H%M%S');video=output/f'rby1_contact_pick_{stamp}.mp4'
    report=RUNTIME_DIR/f'contact_pick_{stamp}.json';label=RUNTIME_DIR/'tabletop_video_label.txt'
    label.write_text('RBY1 | Physical tabletop pick\nOpen hand -> approach -> close -> lift -> release')
    width,height=window_size()
    capture=subprocess.Popen(['/usr/bin/python3','-m','tools.recording.capture_sim_window','--crop','0','0',str(width),str(height)],stdout=subprocess.PIPE,cwd=PROJECT_ROOT)
    with (RUNTIME_DIR/f'contact_recording_{stamp}.log').open('w') as log:
        recorder=subprocess.Popen(['ffmpeg','-y','-loglevel','warning','-f','rawvideo','-pixel_format','bgr0','-framerate','20','-video_size',f'{width}x{height}','-i','pipe:0','-vf',f'drawbox=x=0:y=0:w=iw:h=65:color=black@0.7:t=fill,drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:textfile={label}:reload=1:fontcolor=white:fontsize=15:x=10:y=10','-c:v','libx264','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(video)],stdin=capture.stdout,stderr=log)
        capture.stdout.close()
        try:
            time.sleep(2)
            if capture.poll() is not None or recorder.poll() is not None:
                raise RuntimeError('Viewport capture failed before the manipulation sequence')
            guards=(['--stationary-before-close'] if args.stationary_before_close else [])+(['--no-table-contact'] if args.no_table_contact else [])
            result=subprocess.run([sys.executable,'-m','verification.verify_tabletop_pick','--output',str(report),'--lift',str(args.lift),'--case-label',args.case_label,*guards],cwd=PROJECT_ROOT)
            time.sleep(2)
        finally:
            capture.terminate();capture.wait(timeout=5);recorder.wait(timeout=20)
    if recorder.returncode!=0 or not video.exists() or video.stat().st_size<10000:
        raise RuntimeError('Video encoding failed; inspect the contact_recording log')
    meta={'recording_window_size_px':[width,height],'case_label':args.case_label,'video':str(video),'report':str(report),'passed':bool(result.returncode==0),'recording':'XComposite actual Isaac window at 20 fps; no synthetic frames or object attachment'}
    (RUNTIME_DIR/'latest_contact_recording.json').write_text(json.dumps(meta,indent=2)+'\n');print(json.dumps(meta,indent=2),flush=True)
    if result.returncode:raise SystemExit(result.returncode)


if __name__=='__main__':main()
