"""Record fixed-base cylinder picks at nominal and +/-5/10cm base-frame XY offsets."""
import argparse,json,os,shutil,subprocess,time
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
from tools.contact_pick import wait_for,stop
from tools.scene import snapshot,place
from tools.pose_goal import measured_controlled_tool
from tools.gripper import command,state as hand_state
from tools.tabletop import request,state as object_state
from rby1_mobile_manipulation.runtime import command_lock

CASES=[('BASELINE',0.,0.),('FRONT +5cm',.05,0.),('BACK -5cm',-.05,0.),('LEFT +5cm',0.,.05),('RIGHT -5cm',0.,-.05),('FRONT +10cm',.1,0.),('BACK -10cm',-.1,0.),('LEFT +10cm',0.,.1),('RIGHT -10cm',0.,-.1)]


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--limit',type=int,default=len(CASES));args=p.parse_args()
    if not 1<=args.limit<=len(CASES):raise ValueError('Limit must be 1..9')
    if hand_state()['mode']!='physical_articulated':raise RuntimeError('Physical simulator required')
    with command_lock():pass
    stamp=time.strftime('%Y%m%d_%H%M%S');directory=RUNTIME_DIR/('position_sweep_'+stamp);directory.mkdir()
    output=Path.home()/'Downloads/RBY1';output.mkdir(parents=True,exist_ok=True);video=output/f'rby1_position_sweep_{stamp}.mp4'
    label=RUNTIME_DIR/'tabletop_video_label.txt';label.write_text('RBY1 | Fixed-base position sweep\nSame 75-degree grasp | 60 g cylinder')
    config=json.loads((CONFIG_DIR/'contact_pick_config.json').read_text());generated=directory/'config';shutil.copytree(CONFIG_DIR,generated)
    tuning=json.loads((generated/'grasp_posture_config.json').read_text());tuning.update(grasp_pitch_min_deg=75.,grasp_pitch_max_deg=75.);(generated/'grasp_posture_config.json').write_text(json.dumps(tuning))
    B=np.array(snapshot()['world_transforms']['base']);nominal=(B@np.r_[config['pregrasp_base_xy_m'],0,1])[:3];nominal[2]=config['pregrasp_world_z_m']
    env=os.environ.copy();env['CYCLONEDDS_URI']='';env.setdefault('ROS_DOMAIN_ID','143')
    process=None;capture=None;encoder=None;logs=[];node=None;report={'date':time.strftime('%Y-%m-%d'),'cases':[],'video':str(video),'base_initial_world':B.tolist(),'scope':'Same manually specified 75-degree grasp translated in base XY, same cylinder and fixed table, no base motion or object attachment. All tested cases retained including failures.'}
    def launch(script,extra):
        log=(directory/(script+'.log')).open('w');logs.append(log);started=time.time()
        proc=subprocess.Popen(['bash',str(PROJECT_ROOT/'scripts'/script),f'config_dir:={generated}',*extra],cwd=PROJECT_ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
        return proc,started
    def caption(text):
        tmp=label.with_suffix('.tmp');tmp.write_text(text);tmp.replace(label)
    def recover(T):
        msg=PoseStamped();msg.header.frame_id='world';msg.header.stamp=node.get_clock().now().to_msg();msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,T[:3,3]);msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=rotation_quaternion(T[:3,:3]);pub.publish(msg)
        stable=0;deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            measured=measured_controlled_tool(snapshot());stable=stable+1 if np.linalg.norm(measured[:3,3]-T[:3,3])<.004 else 0
            if stable>=4:return
            rclpy.spin_once(node,timeout_sec=.1)
        raise RuntimeError('Safe open-hand recovery to nominal pregrasp failed')
    try:
        command('open','both');place(nominal)
        process,started=launch('run_grasp_posture_ros.sh',['fixed_base:=true'])
        wait_for(process,started,lambda s:s['phase']=='REACHED_WAITING' and s['position_error_m']<.004 and s['orientation_error_deg']<1.,80)
        stop(process);process=None
        T0=measured_controlled_tool(snapshot());point=T0[:3,3]+config['approach_distance_m']*T0[:3,2]
        try:fixture=object_state()
        except subprocess.CalledProcessError:fixture=None
        if fixture and 'object' in fixture:
            reference=np.array(fixture['object']['initial_position_m'])
            if np.linalg.norm(reference-point)>.03:raise RuntimeError('Restart the physical simulator to create the nominal fixture')
            request('reset');point=reference
        else:
            fixture=request('spawn',point,config['cylinder_radius_m'],config['cylinder_height_m'],config['cylinder_mass_kg']);point=np.array(fixture['object']['initial_position_m'])
        report.update(nominal_object_position_m=point.tolist(),nominal_pregrasp_tcp=T0.tolist())
        place([5,5,2]);process,started=launch('run_stage2_ros.sh',[]);wait_for(process,started,lambda s:s['phase']=='WAITING_FOR_GOAL',15)
        rclpy.init();node=rclpy.create_node('position_sweep_recovery');pub=node.create_publisher(PoseStamped,'/rby1_controller/goal_pose',1)
        deadline=time.monotonic()+5
        while pub.get_subscription_count()==0:
            if time.monotonic()>deadline:raise RuntimeError('Pose subscriber missing')
            rclpy.spin_once(node,timeout_sec=.1)
        capture=subprocess.Popen(['/usr/bin/python3','-m','tools.recording.capture_sim_window','--crop','50','65','656','540'],stdout=subprocess.PIPE,cwd=PROJECT_ROOT)
        log=(directory/'ffmpeg.log').open('w');logs.append(log)
        encoder=subprocess.Popen(['ffmpeg','-y','-loglevel','warning','-f','rawvideo','-pixel_format','bgr0','-framerate','20','-video_size','656x540','-i','pipe:0','-vf',f'drawbox=x=0:y=0:w=iw:h=65:color=black@0.7:t=fill,drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:textfile={label}:reload=1:fontcolor=white:fontsize=15:x=10:y=10','-c:v','libx264','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(video)],stdin=capture.stdout,stderr=log);capture.stdout.close();time.sleep(2)
        if capture.poll() is not None or encoder.poll() is not None:raise RuntimeError('Capture startup failed')
        for index,(name,dx,dy) in enumerate(CASES[:args.limit],1):
            caption(f'{index}/{args.limit} {name} | PLACING\nFixed base | Same 75-degree grasp');command('open');recover(T0)
            offset=B[:3,:3]@np.array([dx,dy,0.]);offset[2]=0.;target=point+offset;request('relocate',target);time.sleep(.6)
            T=T0.copy();T[:3,3]+=offset;posefile=directory/f'{index:02d}_pregrasp.json';posefile.write_text(json.dumps(T.tolist()))
            path=directory/f'{index:02d}_result.json';start=time.monotonic();log=(directory/f'{index:02d}_verification.log').open('w');logs.append(log)
            result=subprocess.run([str(PROJECT_ROOT/'.venv_ros/bin/python'),'-m','verification.verify_tabletop_pick','--pregrasp',str(posefile),'--case-label',f'{index}/{args.limit} {name}','--motion-timeout','25','--output',str(path)],cwd=PROJECT_ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
            measured=json.loads(path.read_text()) if path.exists() else {'passed':False,'error':'Verification exited without a result; see log'}
            case={'name':name,'offset_base_xy_m':[dx,dy],'target_world_m':target.tolist(),'passed':bool(result.returncode==0 and measured.get('passed')),'report':str(path),'lift':measured.get('lift'),'release':measured.get('release'),'error':measured.get('error'),'maximum_base_translation_m':measured.get('maximum_base_translation_m'),'duration_s':time.monotonic()-start}
            report['cases'].append(case);(directory/'summary.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(case),flush=True)
            caption(f'{index}/{args.limit} {name} | {"PASS" if case["passed"] else "FAIL"}\n'+(f'Lift {case["lift"]["minimum_rise_m"]*100:.1f} cm | Slip {case["lift"]["hold_slip_m"]*1000:.1f} mm' if case.get('lift') else str(case.get('error'))));time.sleep(2)
            command('open');recover(T0)
        request('reset');report['completed']=True
        passed=sum(c['passed'] for c in report['cases']);caption(f'POSITION SWEEP COMPLETE | {passed}/{len(report["cases"])} PASS\nFixed base | All tested positions retained');time.sleep(4)
    except Exception as exc:
        report['error']=str(exc);print('SWEEP ERROR',repr(exc),flush=True)
    finally:
        if capture is not None:capture.terminate();capture.wait(timeout=5)
        if encoder is not None:encoder.wait(timeout=20)
        report['encoding_ok']=bool(encoder is not None and encoder.returncode==0 and video.exists() and video.stat().st_size>10000)
        stop(process)
        if node is not None:node.destroy_node();rclpy.shutdown()
        for log in logs:log.close()
        place(nominal);report['base_final_world']=snapshot()['world_transforms']['base'];report['passed_cases']=sum(c['passed'] for c in report['cases']);report['total_cases']=len(report['cases']);(directory/'summary.json').write_text(json.dumps(report,indent=2)+'\n');(RUNTIME_DIR/'latest_position_sweep.json').write_text(json.dumps({'report':str(directory/'summary.json'),'video':str(video),'passed_cases':report['passed_cases'],'total_cases':report['total_cases'],'completed':report.get('completed',False)},indent=2)+'\n')
    print('SUMMARY',directory/'summary.json','VIDEO',video,flush=True)
    if not report.get('completed') or not report['encoding_ok']:raise SystemExit(1)


if __name__=='__main__':main()
