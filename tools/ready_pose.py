"""Apply the research default pose to the local simulator through the SDK."""
import argparse
import json
from tools.context import CONFIG_DIR, RUNTIME_DIR, PROJECT_ROOT
import time

import numpy as np
import rby1_sdk as rby



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--wait', type=float, default=0.0)
    args = parser.parse_args()
    config = json.loads((CONFIG_DIR / 'default_pose.json').read_text())
    session = PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/weekend_session.json'
    if session.exists():
        settings=json.loads(session.read_text())
        if settings.get('enabled'):
            override=settings.get('initial_ready_pose',{})
            for key in ('torso_deg','right_arm_deg','left_arm_deg','head_deg'):
                if key in override:config[key]=override[key]
    selection = PROJECT_ROOT / 'vendor/rby1-sim-isaac/assets/research_environment/selected_profile.json'
    scenario = selection.parent / 'pantry/scenario1.json'
    if selection.exists() and json.loads(selection.read_text()).get('profile') == 'pantry' and scenario.exists():
        cfg = json.loads(scenario.read_text())
        if cfg.get('enabled') and cfg.get('robot_start', {}).get('head_deg') is not None:
            config['head_deg'] = cfg['robot_start']['head_deg']
    robot = rby.create_robot('127.0.0.1:50051', config['model'])
    deadline = time.monotonic() + args.wait
    while not robot.connect():
        if time.monotonic() >= deadline:
            raise RuntimeError('Local simulator is unavailable')
        time.sleep(2)
    # The gRPC listener can precede populated power/servo feedback at startup.
    while True:
        try:
            robot.get_robot_info()
            robot.get_state()
            robot.is_power_on('.*')
            robot.is_servo_on('.*')
            break
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(2)
    for check, action in [(robot.is_power_on, robot.power_on),
                          (robot.is_servo_on, robot.servo_on)]:
        if not check('.*') and not action('.*'):
            raise RuntimeError('Simulator power/servo initialization failed')
    if robot.get_control_manager_state().state in (
        rby.ControlManagerState.State.MajorFault,
        rby.ControlManagerState.State.MinorFault,
    ):
        if not robot.reset_fault_control_manager():
            raise RuntimeError('Control manager fault reset failed')
    if not robot.enable_control_manager():
        raise RuntimeError('Control manager enable failed')

    body = rby.BodyComponentBasedCommandBuilder()
    goals = {}
    for group in ('torso', 'right_arm', 'left_arm'):
        goals[group] = np.deg2rad(config[group + '_deg'])
        command = (rby.JointPositionCommandBuilder()
                   .set_minimum_time(config['minimum_time_s'])
                   .set_position(goals[group])
                   .set_velocity_limit(np.full(len(goals[group]), config['joint_velocity_limit_rad_s'])))
        getattr(body, 'set_' + group + '_command')(command)
    mobility = (rby.SE2VelocityCommandBuilder()
                .set_minimum_time(config['minimum_time_s'])
                .set_velocity([0.0, 0.0], 0.0))
    component = rby.ComponentBasedCommandBuilder().set_body_command(body).set_mobility_command(mobility)
    if 'head_deg' in config:
        goals['head'] = np.deg2rad(config['head_deg'])
        component.set_head_command(rby.JointPositionCommandBuilder().set_minimum_time(config['minimum_time_s'])
                                   .set_position(goals['head']).set_velocity_limit(np.full(2, config['joint_velocity_limit_rad_s'])))
    command = rby.RobotCommandBuilder().set_command(component)
    before = robot.get_state()
    result = robot.send_command(command, 1).get()
    if result.finish_code != rby.RobotCommandFeedback.FinishCode.Ok:
        raise RuntimeError(f'Ready pose command failed: {result.finish_code}')
    model = robot.model()
    deadline = time.monotonic() + 5
    while True:
        state = robot.get_state()
        errors = {group: float(np.max(np.abs(np.rad2deg(
            np.asarray(state.position)[getattr(model, group + '_idx')] - goal))))
            for group, goal in goals.items()}
        if max(errors.values()) <= config['verification_tolerance_deg']:
            break
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Ready pose tracking error (deg): {errors}')
        time.sleep(0.2)
    report = {
        'address': '127.0.0.1:50051', 'finish_code': str(result.finish_code),
        'max_joint_error_deg': errors,
        'actual_deg': {group: np.rad2deg(np.asarray(state.position)[getattr(model, group + '_idx')]).tolist()
                       for group in goals},
        'odometry_before': np.asarray(before.odometry).tolist(),
        'odometry_after': np.asarray(state.odometry).tolist(),
    }
    RUNTIME_DIR.mkdir(parents=True, exist_ok=True)
    (RUNTIME_DIR / 'ready_pose_result.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
