"""Checked plan to the existing continuous executors; exactly one SDK owner."""
import argparse,json,os
from pathlib import Path
from types import SimpleNamespace
from tools.context import CONFIG_DIR
from tools.remote_sequence_runner import run
from rby1_mobile_manipulation.runtime import atomic_json
from rby1_mobile_manipulation.task_plan_contract import configuration_id
from rby1_mobile_manipulation.task_plan_policy import validate_plan

def main():
    p=argparse.ArgumentParser();p.add_argument('directory',type=Path);a=p.parse_args();out=a.directory.resolve()
    plan=json.loads((out/'plan.json').read_text());validate_plan(plan,configuration_id(CONFIG_DIR))
    scenario={'two_table_continuous':'two_table','cart_sink_continuous':'cart_sink','can_transfer':'can_transfer'}[plan['execution_policy']]
    report=dict(success=False,safe_cleanup=True,holding_object=False,placement_verified=False,ready_verified=False,sensor_recovered=False)
    try:
        run(SimpleNamespace(output=out/'episode',scenario=scenario,execute=True,task_plan=plan))
    except Exception as exc:report['message']=str(exc)
    finally:
        result_path=out/'episode/sequence_result.json'
        result=json.loads(result_path.read_text()) if result_path.exists() else {}
        cleanup=result.get('sdk_cleanup',{})
        safe=cleanup.get('sdk_cleanup_complete') and (not cleanup.get('sdk_stream_started') or cleanup.get('measured_hold_confirmed'))
        no_attempt=not (out/'episode/motion_attempt.json').exists()
        report.update(success=result.get('success',False),safe_cleanup=bool(no_attempt or safe and (result.get('sensor_recovered') or not result.get('render_attempted'))),
          sdk_cleanup_verified=bool(safe),sensor_recovered=result.get('sensor_recovered',False),
          holding_object=cleanup.get('holding_object_possible',not (safe or no_attempt)),placement_verified=result.get('motion_completed',False),ready_verified=False)
        if result.get('motion_completed'):
            try:
                from tools.prepare_integrated_yellow import require_common_ready
                import rby1_sdk as rby
                from tools.thor_wired_path import SDK_ADDRESS
                robot=rby.create_robot(SDK_ADDRESS,'a')
                if robot.connect():
                    require_common_ready(SimpleNamespace(model=robot.model()),robot.get_state().position)
                    if robot.get_control_manager_state().control_state==rby.ControlManagerState.ControlState.Idle:report['ready_verified']=True
            except Exception as exc:report['message']='Final ready verification failed: '+str(exc)
        report['success']=bool(report['success'] and report['placement_verified'] and report['ready_verified'])
        atomic_json(out/'skill_result.json',report)
if __name__=='__main__':main()
