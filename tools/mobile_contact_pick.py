"""Continuous mobile base/torso/arm approach, measured settling, then contact pick."""
import argparse,json,os,subprocess,time,shutil,itertools
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
from tools.scene import snapshot,place
from tools.tabletop import request,state as object_state
from tools.gripper import command,state as hand_state
from tools.pose_goal import measured_controlled_tool
from tools.contact_pick import stop
from tools.table_reach import select_standoff
from tools.recording.capture_sim_window import window_size
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.runtime import command_lock
from rby1_mobile_manipulation.core.pick_gate import StationaryPickGate


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.parse_args()
    if hand_state()['mode']!='physical_articulated':raise RuntimeError('Physical simulator required')
    with command_lock():pass
    initial=snapshot();B0=np.array(initial['world_transforms']['base'])
    if np.linalg.norm(B0[:2,3])>.05:raise RuntimeError('Restart the simulator to begin from its origin')
    stamp=time.strftime('%Y%m%d_%H%M%S');run=RUNTIME_DIR/('mobile_pick_'+stamp);run.mkdir();out=Path.home()/'Downloads/RBY1';out.mkdir(parents=True,exist_ok=True);video=out/f'rby1_mobile_pick_{stamp}.mp4'
    generated=run/'config';shutil.copytree(CONFIG_DIR,generated);cfg=json.loads((generated/'grasp_posture_config.json').read_text());cfg.update(grasp_pitch_min_deg=75.,grasp_pitch_max_deg=75.);(generated/'grasp_posture_config.json').write_text(json.dumps(cfg))
    goal=np.array([1.8,-.26,1.167]);axis=np.array([np.cos(np.deg2rad(75.)),0.,-np.sin(np.deg2rad(75.))]);obj=goal+.12*axis
    live=json.loads((generated/'live_blending_config.json').read_text())
    live['tool_frame']=json.loads((generated/'tool_frame.json').read_text())
    sdk=LocalSdk(live)
    reach=select_standoff(sdk.dynamics,sdk.model,sdk.initial.position,live,json.loads((generated/'torso_z_reference.json').read_text()),goal[2])
    (run/'terminal_reach_check.json').write_text(json.dumps(reach,indent=2))
    print('REACH',reach['standoff_m'],flush=True)
    terminal=reach['standoff_m']-.01
    live.update(mobile_standoff_m=terminal,base_stop_enter_m=terminal+.005,base_resume_exit_m=terminal+.09)
    live['workspace_enter']['x'][1]=.75;live['workspace_exit']['x'][1]=.82
    (generated/'live_blending_config.json').write_text(json.dumps(live,indent=2))
    table_config={'center_world_m':[float(obj[0]),float(obj[1]),float(obj[2]-.06-.025)],'half_size_m':[.325,.325,.025],'prepare_distance_m':1.65,'hand_clearance_m':.05,'lift_margin_m':.025,'elbow_above_shoulder_preference_m':-.03,'elbow_posture_gain':20.,'terminal_distance_m':terminal,'elbow_height_limit_m':.085,'tcp_height_overshoot_limit_m':.015}
    mesh_bounds=np.asarray(json.loads((PROJECT_ROOT/'assets/grippers/dg3f_b/model_manifest.json').read_text())['bounds_m'])
    gripper_tcp=np.asarray(live['tool_frame']['gripper_to_tcp'])
    corners=np.asarray(list(itertools.product(*zip(*mesh_bounds))))
    corners=(corners-gripper_tcp[:3,3])@gripper_tcp[:3,:3]
    table_config['hand_bounds_tcp_m']=[corners.min(0).tolist(),corners.max(0).tolist()]
    cfg['table_approach']=table_config
    (generated/'grasp_posture_config.json').write_text(json.dumps(cfg,indent=2))
    env=os.environ.copy();env['CYCLONEDDS_URI']='';env.setdefault('ROS_DOMAIN_ID','143');logs=[];process=None;capture=None;encoder=None;label=RUNTIME_DIR/'tabletop_video_label.txt'
    report={'date':time.strftime('%Y-%m-%d'),'passed':False,'video':str(video),'initial_base_world':B0.tolist(),'pregrasp_target_world_m':goal.tolist(),'object_target_world_m':obj.tolist(),'mobile_samples':[],'scope':'Known-table early hand preparation and IK-checked mobile stance, then stationary cylinder contact grasp. No general obstacle planning or mobile payload transport.'}
    report['terminal_reach_check']=reach
    report['terminal_standoff_m']=terminal
    report['table_approach_config']=table_config
    def caption(text):
        p=label.with_suffix('.tmp');p.write_text(text);p.replace(label)
    def launch(script,extra):
        f=(run/(script+'.log')).open('w');logs.append(f);start=time.time();p=subprocess.Popen(['bash',str(PROJECT_ROOT/'scripts'/script),f'config_dir:={generated}',*extra],cwd=PROJECT_ROOT,env=env,stdout=f,stderr=subprocess.STDOUT);return p,start
    try:
        command('open','both')
        request('spawn',obj,camera_eye=[3.2,-3.1,2.0],camera_target=[.95,-.13,1.0]);place(goal)
        caption('MOBILE APPROACH | Open hand\nBase + torso + right arm blend toward pregrasp')
        width,height=window_size()
        report['recording_window_size_px']=[width,height]
        capture=subprocess.Popen(['/usr/bin/python3','-m','tools.recording.capture_sim_window','--crop','0','0',str(width),str(height)],stdout=subprocess.PIPE,cwd=PROJECT_ROOT)
        f=(run/'ffmpeg.log').open('w');logs.append(f)
        encoder=subprocess.Popen(['ffmpeg','-y','-loglevel','warning','-f','rawvideo','-pixel_format','bgr0','-framerate','20','-video_size',f'{width}x{height}','-i','pipe:0','-vf',f'drawbox=x=0:y=0:w=iw:h=65:color=black@0.7:t=fill,drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:textfile={label}:reload=1:fontcolor=white:fontsize=14:x=10:y=10','-c:v','libx264','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(video)],stdin=capture.stdout,stderr=f);capture.stdout.close();time.sleep(2)
        if capture.poll() is not None or encoder.poll() is not None:raise RuntimeError('Capture unavailable')
        process,started=launch('run_grasp_posture_ros.sh',['fixed_base:=false']);gate=StationaryPickGate();deadline=time.monotonic()+150
        while time.monotonic()<deadline:
            if process.poll() is not None:raise RuntimeError('Mobile controller exited')
            try:s=json.loads((RUNTIME_DIR/'live_blend_status.json').read_text())
            except (FileNotFoundError,json.JSONDecodeError):time.sleep(.1);continue
            if s['wall_time_unix']<started:time.sleep(.1);continue
            if time.time()-s['wall_time_unix']>2:raise RuntimeError('Mobile status stale')
            if s['phase'] in ('ERROR','STOPPED','STOP_FAILED'):raise RuntimeError('Mobile controller interrupted: '+str(s.get('error')))
            report['mobile_samples'].append(s)
            fixture=object_state()
            if 'table_robot_contact_reports' not in fixture:raise RuntimeError('Simulator table contact monitoring unavailable; restart updated simulator')
            if fixture['table_robot_contact_reports']>0:raise RuntimeError('Robot contacted tabletop during approach')
            if s.get('environment_guard_active'):raise RuntimeError('Table clearance guard stopped unsafe approach')
            caption(f'MOBILE | {s.get("table_approach_phase",s["phase"])}\nDistance {s["rho_m"]:.2f} m | Arm weight {s["arm_weight"]:.2f} | TCP error {s["position_error_m"]*1000:.0f} mm')
            if gate.update(s,time.time()):report['mobile_settle_gate']={'passed':True,'hold_s':gate.hold_s,'status':s};break
            time.sleep(.1)
        else:raise RuntimeError('Mobile approach failed to settle')
        samples=report['mobile_samples']
        arm_idx=list(sdk.model.right_arm_idx);torso_idx=list(sdk.model.torso_idx)
        for i,s in enumerate(samples):
            arm_speed=torso_speed=0.
            if i:
                previous=samples[i-1];dt=s['scene_simulation_time_s']-previous['scene_simulation_time_s']
                if dt>1e-4:
                    velocity=(np.asarray(s['joint_positions_rad'])-np.asarray(previous['joint_positions_rad']))/dt
                    arm_speed=float(np.linalg.norm(velocity[arm_idx]));torso_speed=float(np.linalg.norm(velocity[torso_idx]))
            s.update(measured_arm_speed_rad_s=arm_speed,measured_torso_speed_rad_s=torso_speed)
        overlap=[s for s in samples if s['base_active'] and abs(s['measured_axle_v_m_s'])>.01 and s['arm_weight']>.05 and s['measured_arm_speed_rad_s']>.02]
        triple=[s for s in overlap if s['measured_torso_speed_rad_s']>.005]
        far=[s for s in samples if s['rho_m']>.95 and s['arm_weight']<.06 and abs(s['measured_axle_v_m_s'])>.025];prepared=[s for s in far if s['ready_arm_joint_error_deg']<5 and s['ready_torso_joint_error_deg']<5]
        report['approach_validation']={'base_translation_m':max(float(np.linalg.norm(np.array(s['base_world'])[:2,3]-B0[:2,3])) for s in samples),'base_arm_overlap_samples':len(overlap),'base_torso_arm_overlap_samples':len(triple),'far_ready_samples':len(prepared),'final_tcp_error_m':samples[-1]['position_error_m']}
        active=[s for s in samples if s['ee_reference_active'] and s['measured_arm_speed_rad_s']>.02]
        raised=[s for s in samples if s.get('table_tcp_raised')]
        report['approach_validation'].update(first_arm_activation_distance_m=active[0]['rho_m'] if active else None,
            hand_raised_distance_m=raised[0]['rho_m'] if raised else None,final_distance_m=samples[-1]['rho_m'],
            maximum_tcp_height_m=max(s['tcp_world_m'][2] for s in samples),
            posture_envelope_active_samples=sum(s.get('table_posture_velocity_correction',0.)>1e-6 for s in samples),
            maximum_elbow_above_shoulder_m=max(s['right_elbow_above_shoulder_m'] for s in samples),
            minimum_hand_clearance_over_table_m=min((s['table_open_hand_clearance_m'] for s in samples if s['table_hand_over_table']),default=None))
        fixture=object_state()
        report['approach_contact_monitoring']={k:fixture.get(k) for k in ('table_robot_contact_reports','table_object_contact_reports','table_contact_monitored_body_count')}
        a=report['approach_validation'];m=report['approach_contact_monitoring']
        report['approach_passed']=bool(a['base_translation_m']>.8 and len(overlap)>=3 and len(triple)>=3
            and bool(active) and active[0]['rho_m']>1.1 and bool(raised) and raised[0]['rho_m']>.85
            and a['final_distance_m']>=terminal-.02 and a['final_tcp_error_m']<.005
            and a['maximum_tcp_height_m']<goal[2]+.03 and a['maximum_elbow_above_shoulder_m']<.10
            and a['minimum_hand_clearance_over_table_m'] is not None and a['minimum_hand_clearance_over_table_m']>.02
            and m['table_robot_contact_reports']==0 and m['table_object_contact_reports']>0
            and m['table_contact_monitored_body_count']>24)
        print('APPROACH',report['approach_validation'],'PASSED',report['approach_passed'],flush=True)
        if not report['approach_passed']:raise RuntimeError('Early preparation / reachable stop validation failed')
        stop(process);process=None
        T=measured_controlled_tool(snapshot());T[:3,3]=np.array(object_state()['position_m'])-.12*T[:3,2];pose=run/'aligned_pregrasp.json';pose.write_text(json.dumps(T.tolist()));place([5,5,2])
        request('view',camera_eye=[obj[0]+1.1,obj[1]-1.7,1.7],camera_target=[obj[0]-.20,obj[1]+.08,1.04]);caption('BASE SETTLED | Stationary contact pick\nMeasured orientation retained; hand remains open')
        process,started=launch('run_stage2_ros.sh',[]);deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            s=json.loads((RUNTIME_DIR/'live_blend_status.json').read_text())
            if s['wall_time_unix']>=started and s['phase']=='WAITING_FOR_GOAL':break
            if process.poll() is not None:raise RuntimeError('Pick controller exited')
            time.sleep(.1)
        else:raise RuntimeError('Pick controller not ready')
        f=(run/'pick.log').open('w');logs.append(f);pick_path=run/'pick_result.json'
        result=subprocess.run([str(PROJECT_ROOT/'.venv_ros/bin/python'),'-m','verification.verify_tabletop_pick','--pregrasp',str(pose),'--stationary-before-close','--no-table-contact','--case-label','MOBILE PICK','--output',str(pick_path)],cwd=PROJECT_ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
        pick=json.loads(pick_path.read_text());report['pick_report']=str(pick_path);report['pick_passed']=bool(result.returncode==0 and pick['passed']);report['pick_lift']=pick.get('lift');report['close_gate']=pick.get('close_gate');report['pick_base_motion_m']=pick.get('maximum_base_translation_m')
        fixture=object_state()
        report['table_robot_contact_reports']=fixture['table_robot_contact_reports']
        report['table_object_contact_reports']=fixture.get('table_object_contact_reports',0)
        report['table_contact_monitored_body_count']=fixture.get('table_contact_monitored_body_count',0)
        report['passed']=bool(report['approach_passed'] and report['table_robot_contact_reports']==0 and report['pick_passed'] and pick.get('close_gate',{}).get('passed'))
        caption(f'MOBILE PICK | {"PASS" if report["passed"] else "NOT PASSED"}\nBase/arm overlap {len(overlap)} samples | Contact pick {report["pick_passed"]}');time.sleep(3)
    except Exception as exc:report['error']=str(exc);print('ERROR',repr(exc),flush=True)
    finally:
        if capture is not None:capture.terminate();capture.wait(timeout=5)
        if encoder is not None:encoder.wait(timeout=20)
        stop(process)
        for f in logs:f.close()
        report['encoding_ok']=bool(encoder is not None and encoder.returncode==0 and video.exists() and video.stat().st_size>10000)
        (run/'summary.json').write_text(json.dumps(report,indent=2)+'\n');(RUNTIME_DIR/'latest_mobile_pick.json').write_text(json.dumps({'report':str(run/'summary.json'),'video':str(video),'passed':report['passed'],'approach_passed':report.get('approach_passed',False)},indent=2)+'\n');print('REPORT',run/'summary.json','VIDEO',video,'PASSED',report['passed'],flush=True)
    if not report['passed']:raise SystemExit(1)


if __name__=='__main__':main()
