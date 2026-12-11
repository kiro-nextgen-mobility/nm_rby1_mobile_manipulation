"""Explicit, slow recovery from a fault-held blue approach to approved ready.

Run only after the previous SDK owner stops. No scene reset or object command.
The normal task's fixed-reference guards and configuration are unchanged.
"""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT, CONFIG_DIR, RUNTIME_DIR
from tools.physical_pick_place import Manipulator
from tools.apply_yaw_z_place import body
from tools.table_work_stance import TableWorkGuard
from tools.simulation_clock import SmoothSimulationClock
from tools.scene import snapshot
from rby1_mobile_manipulation.models import ControlCommand
from rby1_mobile_manipulation.runtime import atomic_json, command_lock


def recovery_fraction(elapsed, duration):
    t = float(np.clip(elapsed/duration, 0., 1.))
    return t*t*t*(10.+t*(-15.+6.*t))


def validate_recovery_geometry(m, start, goal, guard, duration):
    displacement=np.max(abs(np.asarray(goal)[m.ix]-np.asarray(start)[m.ix]))
    if displacement*1.875/duration>.5 or displacement*(10/math.sqrt(3))/duration**2>.8:
        raise RuntimeError('Recovery duration exceeds conservative joint speed/acceleration limits')
    reference = body(m, goal)[:2,3].copy()
    start_error = float(np.linalg.norm(body(m, start)[:2,3]-reference))
    rows = []
    # Check both straight joint geometry and the actual quintic time curve.
    fractions = np.unique(np.r_[np.linspace(0.,1.,101),
        [recovery_fraction(t,duration) for t in np.linspace(0.,duration,151)]])
    for fraction in fractions:
        q = start+fraction*(goal-start)
        torso = body(m,q)
        result = guard.check(m.B,q)
        rows.append(dict(fraction=float(fraction),body_xy_error_m=float(np.linalg.norm(torso[:2,3]-reference)),
                         minimum_3d_gap_m=result['minimum_gap_m']))
        if torso[2,2] < math.cos(math.radians(1.2)):
            raise RuntimeError('Recovery planned torso level constraint')
    errors = np.array([r['body_xy_error_m'] for r in rows])
    if np.any(np.diff(errors) > 2e-5) or errors[-1] > .0002:
        raise RuntimeError('Recovery planned XY must contract monotonically to approved ready')
    return dict(passed=True,initial_body_xy_error_m=start_error,planned_final_body_xy_error_m=float(errors[-1]),
                minimum_3d_gap_m=min(r['minimum_3d_gap_m'] for r in rows),samples=len(rows),rows=rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name',required=True)
    parser.add_argument('--duration',type=float,default=3.)
    parser.add_argument('--plan-only',action='store_true')
    parser.add_argument('--hold-ready',action='store_true')
    args=parser.parse_args()
    if not 3. <= args.duration <= 10. or Path(args.name).name != args.name:
        parser.error('Use a simple name and duration within 3..10 simulation seconds')
    out=PROJECT_ROOT/'verification/recovery_20261030'/args.name
    out.mkdir(parents=True,exist_ok=False)
    stops=[RUNTIME_DIR/n for n in ('stop_recover_blue_ready','stop_pick_place','stop_frozen_blend')]
    with command_lock():
        if not args.plan_only:
            for stop in stops:stop.unlink(missing_ok=True)
        m=Manipulator(out,start_stream=False,speed_scale=1.)
        m.object_id='blue_can';m.loaded=False;m.stop_paths=stops;m.phase='RECOVER_BLUE_READY'
        m.sdk.config.update(max_joint_speed_rad_s=.5,max_joint_acceleration_rad_s2=.8)
        ready=json.loads((CONFIG_DIR/'default_pose.json').read_text())
        start=m.q.copy();goal=start.copy();goal[m.ai]=np.deg2rad(ready['right_arm_deg']);goal[m.ti]=np.deg2rad(ready['torso_deg'])
        original_reference=body(m,goal)[:2,3].copy()
        original_base=m.B.copy();initial_object=m.obj().copy()
        guard=TableWorkGuard(m,table_id='table1',work_pose=[m.B[0,3],m.B[1,3],math.atan2(m.B[1,0],m.B[0,0])])
        m.work_table_guard=guard
        try:
            plan=validate_recovery_geometry(m,start,goal,guard,args.duration)
            atomic_json(out/'plan.json',dict(plan,duration_sim_s=args.duration,start_q=start.tolist(),goal_q=goal.tolist(),
                original_torso_reference_xy_m=original_reference.tolist(),scene_reset=False,object_command=False))
            if args.plan_only:
                atomic_json(out/'result.json',dict(passed=True,scope='read_only_plan',executed=False));return
            m.q=start.copy();m.sdk.start()
            m.sdk.send(ControlCommand(m.q[m.ai],m.q[m.ti],0.,0.,{}))
            initial=snapshot();t0=initial['simulation_time_s'];wall0=time.monotonic()
            clock=SmoothSimulationClock(t0,initial['wall_time_unix'])
            def sample(now,command):
                fraction=recovery_fraction(clock.now(now)-t0,args.duration)
                q=start+fraction*(goal-start)
                return ControlCommand(q[m.ai],q[m.ti],0.,0.,command.status)
            m.sdk.set_command_sampler(sample)
            log=(out/'recovery.jsonl').open('w',buffering=1)
            while True:
                scene=snapshot();sim=scene['simulation_time_s'];clock.observe(sim,scene['wall_time_unix'])
                elapsed=sim-t0;fraction=recovery_fraction(elapsed,args.duration);m.q=start+fraction*(goal-start)
                # Explicit recovery-only moving reference, bounded against the
                # measured torso. Ordinary operation restores the original one.
                expected=body(m,m.q)[:2,3].copy();m.torso_xy_reference=expected
                actual=np.array(m.sdk.state().position);actual_body=body(m,actual)
                tracking=float(np.max(abs(actual[m.ix]-m.q[m.ix])))
                if tracking>.04:raise RuntimeError('Recovery joint tracking exceeds 0.04rad')
                if np.linalg.norm(actual_body[:2,3]-expected)>.008:raise RuntimeError('Recovery actual-versus-planned torso XY exceeds 8mm')
                if actual_body[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Recovery actual torso level constraint')
                guard.check(np.array(scene['world_transforms']['base']),actual)
                if np.linalg.norm(np.array(scene['world_transforms']['base'])[:2,3]-original_base[:2,3])>.01:
                    raise RuntimeError('Recovery base moved beyond 1cm')
                m.check();m.sdk.send(ControlCommand(m.q[m.ai],m.q[m.ti],0.,0.,{}))
                row=dict(phase=m.phase,simulation_time_s=sim,elapsed_sim_s=elapsed,fraction=fraction,
                    joint_tracking_rad=tracking,planned_body_xy_m=expected.tolist(),actual_body_xy_m=actual_body[:2,3].tolist(),
                    actual_vs_planned_xy_m=float(np.linalg.norm(actual_body[:2,3]-expected)),
                    actual_vs_approved_xy_m=float(np.linalg.norm(actual_body[:2,3]-original_reference)))
                log.write(json.dumps(row)+'\n');atomic_json(out/'status.json',row)
                if elapsed>=args.duration+.8:
                    if tracking>.01 or np.linalg.norm(actual_body[:2,3]-original_reference)>.004:
                        if elapsed<args.duration+3.:continue
                        raise RuntimeError('Recovery did not settle at approved ready')
                    break
                if time.monotonic()-wall0>60:raise RuntimeError('Recovery wall-time timeout')
                time.sleep(.02)
            log.close();m.sdk.set_command_sampler(None);m.q=goal.copy();m.torso_xy_reference=original_reference
            m.phase='HOLD_READY';m.check()
            if np.linalg.norm(m.obj()-initial_object)>.002:raise RuntimeError('Blue can moved during recovery')
            atomic_json(out/'result.json',dict(passed=True,scope='explicit_fault_recovery',executed=True,
                actual_final_body_xy_error_m=float(np.linalg.norm(actual_body[:2,3]-original_reference)),
                planned_final_body_xy_error_m=plan['planned_final_body_xy_error_m'],joint_tracking_rad=tracking,
                duration_sim_s=elapsed,scene_reset=False,object_command=False,blue_can_unmoved=True,
                final_phase=m.phase,original_fixed_reference_restored=True))
            print('RECOVERY_COMPLETE approved ready',flush=True)
            while args.hold_ready and not any(p.exists() for p in stops):
                m.check();m.sdk.send(ControlCommand(goal[m.ai],goal[m.ti],0.,0.,{}));time.sleep(.05)
        except Exception as exc:
            m.sdk.set_command_sampler(None)
            if m.sdk.stream is not None:
                m.q=np.array(m.sdk.state().position)
                m.fault_hold()
            atomic_json(out/'result.json',dict(passed=False,error=str(exc),phase=m.phase,scene_reset=False,object_command=False))
            raise
        finally:
            m.close()


if __name__=='__main__':main()
