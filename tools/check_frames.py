"""Compare live PhysX link poses with SDK FK at the same captured joint state."""
import json
from tools.context import RUNTIME_DIR
import subprocess
import time

import numpy as np
import rby1_sdk as rby



def pose_error(actual, predicted):
    cosine = np.clip((np.trace(actual[:3, :3].T @ predicted[:3, :3]) - 1) / 2, -1, 1)
    return {'position_error_mm': float(np.linalg.norm(actual[:3, 3] - predicted[:3, 3]) * 1000),
            'orientation_error_deg': float(np.rad2deg(np.arccos(cosine)))}


def main():
    raw = subprocess.check_output(['docker', 'exec', 'rby1-research-isaac61',
                                   'cat', '/tmp/rby1_frame_snapshot.json'], text=True)
    snapshot = json.loads(raw)
    if time.time() - snapshot['wall_time_unix'] > 5:
        raise RuntimeError('PhysX snapshot is stale')
    robot = rby.create_robot('127.0.0.1:50051', 'a')
    if not robot.connect():
        raise RuntimeError('Local simulator SDK connection failed')
    model = robot.model()
    joint_by_name = dict(zip(snapshot['joint_names'], snapshot['joint_positions_rad']))
    q = np.array([joint_by_name[name] for name in model.robot_joint_names])
    dynamics = robot.get_dynamics()
    state = dynamics.make_state(['base', 'link_right_arm_6', 'ee_right'], model.robot_joint_names)
    state.set_q(q)
    dynamics.compute_forward_kinematics(state)
    sdk_wrist = np.asarray(dynamics.compute_transformation(state, 0, 1))
    sdk_ee = np.asarray(dynamics.compute_transformation(state, 0, 2))
    tool_offset = np.asarray(dynamics.compute_transformation(state, 1, 2))
    world_base = np.asarray(snapshot['world_transforms']['base'])
    world_wrist = np.asarray(snapshot['world_transforms']['link_right_arm_6'])
    actual_wrist = np.linalg.inv(world_base) @ world_wrist
    world_ee = world_wrist @ tool_offset
    actual_ee = np.linalg.inv(world_base) @ world_ee
    report = {
        'method': 'Live PhysX base/wrist poses vs SDK FK using the same PhysX joint sample',
        'ee_definition': 'ee_right = link_right_arm_6 composed with SDK fixed tool transform; no gripper mounted',
        'snapshot': snapshot,
        'tool_offset_wrist_to_ee': tool_offset.tolist(),
        'sdk_base_to_ee': sdk_ee.tolist(),
        'physx_derived_base_to_ee': actual_ee.tolist(),
        'physx_derived_world_to_ee': world_ee.tolist(),
        'wrist_comparison': pose_error(actual_wrist, sdk_wrist),
        'ee_comparison': pose_error(actual_ee, sdk_ee),
    }
    report['passed'] = (report['ee_comparison']['position_error_mm'] < 1.0
                        and report['ee_comparison']['orientation_error_deg'] < 0.1)
    output = RUNTIME_DIR / 'ee_frame_verification.json'
    RUNTIME_DIR.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'snapshot'}, indent=2))
    if not report['passed']:
        raise SystemExit('Frame check outside 1 mm / 0.1 deg tolerance')


if __name__ == '__main__':
    main()
