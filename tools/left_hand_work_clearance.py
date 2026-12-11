"""Scoped left-hand parking before close table work; one caller-owned SDK only."""
import json
import math
import time
import numpy as np
from tools.context import CONFIG_DIR, SIMULATOR_CONTAINER
from tools.scene import snapshot
from tools.gripper import state as hand_state
from tools.check_direct_ready_return import open_link_hulls
from tools.table_work_stance import _collision_geometry, segment_box_distance
from rby1_mobile_manipulation.models import ControlCommand
from rby1_mobile_manipulation.runtime import atomic_json
from rby1_mobile_manipulation.adapters.sim_json import read_sim_json


def axis_box_gap(vertices, axis, lo, hi):
    """A single separating coordinate is a sufficient collision certificate."""
    axis = np.asarray(axis, dtype=float)
    projection = np.asarray(vertices)@axis
    middle = ((np.asarray(lo)+hi)/2)@axis
    radius = ((np.asarray(hi)-lo)/2)@abs(axis)
    return float(max(projection.min()-middle-radius, middle-radius-projection.max()))


def find_separating_axis(vertices, normals, edges, lo, hi, minimum=0.):
    """Find one sufficient SAT axis using bounded 64-axis blocks, then stop.

    This runs once while planning, never in the real-time parking loop. It does
    not allocate the mesh-vertices by all-axes Cartesian product.
    """
    vertices, normals, edges = map(lambda value: np.asarray(value, dtype=float), (vertices, normals, edges))
    middle = (np.asarray(lo)+hi)/2
    half = (np.asarray(hi)-lo)/2
    # Try the independently verified source-rim direction first. It remains
    # only a candidate: actual projected separation is required at every pose.
    rim_axis = np.array([[0., -math.sin(math.radians(40.)), math.cos(math.radians(40.))]])
    groups = (np.eye(3), rim_axis, normals,
              np.cross(edges[:, None, :], np.eye(3)[None, :, :]).reshape(-1, 3))
    for group in groups:
        for first in range(0, len(group), 64):
            axes = group[first:first+64]
            length = np.linalg.norm(axes, axis=1)
            valid = length > 1e-7
            axes = axes[valid]/length[valid, None]
            if not len(axes):
                continue
            projection = vertices@axes.T
            center = middle@axes.T
            radius = half@abs(axes).T
            gaps = np.maximum(projection.min(axis=0)-center-radius,
                              center-radius-projection.max(axis=0))
            candidates = np.flatnonzero(gaps >= minimum)
            if len(candidates):
                index = int(candidates[np.argmax(gaps[candidates])])
                return axes[index].copy(), float(gaps[index])
    raise RuntimeError('No sufficient left-hand separation certificate')


class LeftHandWorkGeometry:
    """Private-state FK of left-arm capsules and open hand against pink walls."""
    def __init__(self, m, scene=None):
        scene = snapshot() if scene is None else scene
        left_mount = next(row for row in scene['mounted_tools'] if row['side'] == 'left')
        mount = np.asarray(left_mount['mount_matrix_row_major_usd']).T
        tcp = np.asarray(json.loads((CONFIG_DIR/'tool_frame.json').read_text())['gripper_to_tcp'])
        self.tool = mount@tcp
        self.dynamics = m.d
        _, shapes = _collision_geometry('table1')
        self.shapes = [shape for shape in shapes if shape['link'].startswith('link_left_arm_')]
        self.links = ['base']+sorted({shape['link'] for shape in self.shapes} | {'link_left_arm_6'})
        self.indices = {name: i for i, name in enumerate(self.links)}
        self.state = self.dynamics.make_state(self.links, m.sdk.model.robot_joint_names)
        self.hulls = open_link_hulls()
        self.certificates = {}
        pantry = read_sim_json('rby1_pantry_state.json', SIMULATOR_CONTAINER)
        self.boxes = []
        for obstacle in pantry['obstacles']:
            name = obstacle['prim_path']
            if name.startswith('/World/PantryTwoTables/Collisions/pink_box_') and obstacle.get('collision_enabled'):
                pose = np.asarray(obstacle['world_pose'])
                half = abs(pose[:3, :3])@np.asarray(obstacle['size_m'])/2
                self.boxes.append((name, pose[:3, 3]-half, pose[:3, 3]+half))
        if len(self.boxes) != 5:
            raise RuntimeError('Expected five live enabled pink-box colliders')
        self.front_top = next(hi[2] for name, lo, hi in self.boxes if name.endswith('/pink_box_front'))

    def prime(self, B, q):
        return self.metrics(B, q, search_certificates=True)

    def metrics(self, B, q, search_certificates=False):
        self.state.set_q(np.asarray(q))
        self.dynamics.compute_forward_kinematics(self.state)
        transforms = {name: np.asarray(B)@np.array(self.dynamics.compute_transformation(self.state, 0, index))
                      for name, index in self.indices.items()}
        rows = []
        for shape in self.shapes:
            transform = transforms[shape['link']]
            a = transform[:3, :3]@shape['a']+transform[:3, 3]
            b = transform[:3, :3]@shape['b']+transform[:3, 3]
            for name, lo, hi in self.boxes:
                rows.append(dict(body=shape['path'], obstacle=name,
                                 gap_m=segment_box_distance(a, b, lo, hi)-shape['radius']))
        hand = transforms['link_left_arm_6']@self.tool
        tip_min_z = None
        for link, points, normals, edges in self.hulls:
            vertices = points@hand[:3, :3].T+hand[:3, 3]
            if link == 'l_dg_1_tip':
                tip_min_z = float(vertices[:, 2].min())
            for name, lo, hi in self.boxes:
                # AABB coordinate separation is sufficient for all ordinary
                # pairs. Near the one known tip/rim contact, reuse a separating
                # axis established once before execution; no full SAT at runtime.
                gap = float(np.maximum(vertices.min(0)-hi, lo-vertices.max(0)).max())
                key = ('/World/RBY1/DG3FB_left/'+link, name)
                if gap < .008 and key not in self.certificates and search_certificates:
                    is_known = link == 'l_dg_1_tip' and name.endswith('/pink_box_front')
                    axis, _ = find_separating_axis(vertices, normals@hand[:3, :3].T,
                        edges@hand[:3, :3].T, lo, hi, minimum=0. if is_known else .008)
                    self.certificates[key] = axis
                if key in self.certificates:
                    gap = max(gap, axis_box_gap(vertices, self.certificates[key], lo, hi))
                rows.append(dict(body=key[0], obstacle=name, gap_m=gap))
        if tip_min_z is None:
            raise RuntimeError('Left finger-tip geometry is absent')
        return dict(minimum=min(rows, key=lambda row: row['gap_m']), rows=rows,
                    contact_tip_top_clearance_m=tip_min_z-self.front_top)

    def check(self, B, q):
        metrics = self.metrics(B, q)
        if metrics['minimum']['gap_m'] < .008:
            raise RuntimeError('Left hand/arm pink-box clearance below 8mm: '+str(metrics['minimum']))
        return metrics


def validate_parking_path(geometry, B, start, target, left_indices, known_pairs=()):
    """Require escape to separate monotonically and finish with full clearance."""
    known_pairs = set(map(tuple, known_pairs))
    previous_height = -float('inf')
    rows = []
    for fraction in np.linspace(0., 1., 81):
        q = start.copy()
        q[left_indices] = start[left_indices]+fraction*(target[left_indices]-start[left_indices])
        metrics = geometry.metrics(B, q)
        height = metrics['contact_tip_top_clearance_m']
        if height < previous_height-1e-7:
            raise RuntimeError('Left finger escape does not monotonically clear the pink rim')
        previous_height = height
        for pair in metrics['rows']:
            key = (pair['body'], pair['obstacle'])
            if key not in known_pairs and pair['gap_m'] < .008:
                raise RuntimeError('Left parking path approaches another pink-box surface: '+str(pair))
            if key in known_pairs and pair['gap_m'] < -.001:
                raise RuntimeError('Left escape would penetrate the known pink-box surface')
        rows.append(dict(fraction=float(fraction), minimum=metrics['minimum'],
                         contact_tip_top_clearance_m=height))
    geometry.check(B, target)
    return rows


def park_left_hand(m, out, target_elbow_deg=-135.):
    """Park only the left elbow; body/right grasp/base stay at their actual pose."""
    scene = snapshot()
    B = np.array(scene['world_transforms']['base'])
    start = np.array(m.sdk.state().position)
    left = list(m.sdk.model.left_arm_idx)
    target = start.copy()
    # Only this small, prechecked elbow fold is admitted by the local escape.
    if target_elbow_deg != -135. or abs(math.degrees(start[left[3]])-target_elbow_deg) > 6.:
        raise RuntimeError('Left work parking is scoped to the approved five-degree elbow fold')
    target[left[3]] = math.radians(target_elbow_deg)
    if np.any(target[left] <= m.lo[left]+.03) or np.any(target[left] >= m.hi[left]-.03):
        raise RuntimeError('Left parking target violates model joint limits')
    geometry = LeftHandWorkGeometry(m, scene)
    grip = hand_state()
    contacts = grip.get('pantry_table_contacts', [])
    known = []
    for contact in contacts:
        pair = (contact.get('hand_body', ''), contact.get('environment_body', ''))
        if pair != ('/World/RBY1/DG3FB_left/l_dg_1_tip', '/World/PantryTwoTables/Collisions/pink_box_front'):
            raise RuntimeError('Unexpected furniture contact before left parking: '+str(pair))
        known.append(pair)
    geometry.prime(B, start)
    table_guard = getattr(m, 'work_table_guard', None)
    if abs(math.degrees(start[left[3]])-target_elbow_deg) < .6 and not contacts:
        # Preserve a settled native elbow (e.g. -135.02deg), rather than
        # extending it to erase hundredths of a degree in an escape direction.
        metrics = geometry.check(B, start)
        if table_guard is not None:
            table_guard.check(B, start)
        m.sdk.left_arm_hold = start[left].copy()
        m.sdk.config.update(left_arm_hold_speed_rad_s=.25, left_arm_hold_acceleration_rad_s2=.8)
        m.q = start.copy()
        m.B = B.copy()
        m.left_arm_parked = True
        m.left_hand_box_guard = geometry
        m.phase = 'PARK_LEFT_CLEARANCE_ALREADY_PARKED'
        m.sdk.send(ControlCommand(start[m.ai], start[m.ti], 0., 0., {}))
        result = dict(passed=True, already_parked=True, minimum=metrics['minimum'],
                      final_left_arm_deg=np.rad2deg(start[left]).tolist(),
                      physical_furniture_contacts=[], same_sdk_owner=True,
                      current_grasp_preserved=True, nonzero_left_motion_commands=0)
        out.mkdir(parents=True, exist_ok=False)
        atomic_json(out/'plan.json', result)
        atomic_json(out/'result.json', result)
        return result
    checks = validate_parking_path(geometry, B, start, target, left, known)
    if table_guard is not None:
        for fraction in np.linspace(0., 1., 41):
            table_guard.check(B, start+fraction*(target-start))
    out.mkdir(parents=True, exist_ok=False)
    atomic_json(out/'plan.json', dict(start_q=start.tolist(), target_q=target.tolist(),
                target_elbow_deg=target_elbow_deg, checks=checks,
                known_contact_pairs=known, right_grasp_unchanged=True,
                native_left_velocity_rad_s=.25, native_left_acceleration_rad_s2=.8))
    # Time-limited exception starts after preflight, never during its CPU work.
    started = snapshot()['simulation_time_s']
    m.phase = 'PARK_LEFT_CLEARANCE'
    m.left_clearance_contact_escape = dict(until_sim_s=started+3., pairs=known)
    m.sdk.config.update(left_arm_hold_speed_rad_s=.25, left_arm_hold_acceleration_rad_s2=.8)
    m.sdk.left_arm_hold = target[left].copy()
    m.q = start.copy()
    best_height = -float('inf')
    maximum_right_error = 0.
    try:
        while True:
            scene = m.check()
            actual = np.array(m.sdk.state().position)
            current_B = np.array(scene['world_transforms']['base'])
            if np.linalg.norm(current_B[:2, 3]-B[:2, 3]) > .003:
                raise RuntimeError('Base moved during stationary left-hand parking')
            right_error = float(np.max(abs(actual[m.ix]-start[m.ix])))
            maximum_right_error = max(maximum_right_error, right_error)
            if right_error > math.radians(1.):
                raise RuntimeError('Right arm/body moved during left-hand parking')
            metrics = geometry.metrics(current_B, actual)
            height = metrics['contact_tip_top_clearance_m']
            if height < best_height-.001:
                raise RuntimeError('Measured left finger escape moved back toward the pink rim')
            best_height = max(best_height, height)
            for pair in metrics['rows']:
                if (pair['body'], pair['obstacle']) not in known and pair['gap_m'] < .007:
                    raise RuntimeError('Measured left parking approached an unapproved pink surface')
            # Existing check() continues enforcing physical slip, torso and all
            # furniture contacts except the exact initial short escape pair.
            m.sdk.send(ControlCommand(start[m.ai], start[m.ti], 0., 0., {}))
            finished_contacts = hand_state().get('pantry_table_contacts', [])
            if np.max(abs(actual[left]-target[left])) < math.radians(.6) and not finished_contacts:
                geometry.check(current_B, actual)
                if table_guard is not None:
                    table_guard.check(current_B, actual)
                m.q = actual.copy()
                m.B = current_B.copy()
                m.left_arm_parked = True
                m.left_hand_box_guard = geometry
                result = dict(passed=True, minimum=metrics['minimum'],
                    final_left_arm_deg=np.rad2deg(actual[left]).tolist(),
                    maximum_right_body_error_deg=math.degrees(maximum_right_error),
                    physical_furniture_contacts=[], known_escape_pairs=known,
                    current_grasp_preserved=True, same_sdk_owner=True)
                atomic_json(out/'result.json', result)
                return result
            if scene['simulation_time_s']-started > 3.:
                raise RuntimeError('Left hand did not separate from pink rim in the short escape window')
            time.sleep(.025)
    except Exception:
        # A fault must freeze the actual left arm, not keep chasing its endpoint.
        m.sdk.left_arm_hold = np.array(m.sdk.state().position)[left].copy()
        raise
    finally:
        if hasattr(m, 'left_clearance_contact_escape'):
            del m.left_clearance_contact_escape
