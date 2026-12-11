"""Pure 3-D checks for the short, target-table work stance corridor.

This module never connects to the SDK, commands the robot, or changes the scene.
It uses a separate dynamics state and the enabled, authored USD collision shapes.
Only callers in ALIGN/DEPART may consider replacing their target-table 2-D test;
Nav2 TRANSIT must retain its normal complete-map checks.
"""
from functools import lru_cache
import json
import math
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT


def segment_box_distance(a, b, lo, hi):
    """Exact distance from a closed segment to a closed axis-aligned box."""
    a, b, lo, hi = map(lambda x: np.asarray(x, float), (a, b, lo, hi))
    delta = b-a
    times = [0., 1.]
    for axis in range(3):
        if abs(delta[axis]) > 1e-12:
            for boundary in (lo[axis], hi[axis]):
                t = (boundary-a[axis])/delta[axis]
                if 0. < t < 1.:
                    times.append(float(t))
    times = sorted(set(times))
    candidates = list(times)
    # Between plane crossings, the squared distance is a quadratic with a
    # fixed set of active coordinates. Include its constrained minimizer.
    for left, right in zip(times[:-1], times[1:]):
        middle = a+(left+right)*.5*delta
        active = (middle < lo) | (middle > hi)
        boundary = np.where(middle < lo, lo, hi)
        denominator = float(delta[active]@delta[active])
        if denominator > 1e-15:
            t = -(a[active]-boundary[active])@delta[active]/denominator
            candidates.append(float(np.clip(t, left, right)))
    return min(float(np.linalg.norm(np.maximum(0., np.maximum(
        lo-(a+t*delta), (a+t*delta)-hi)))) for t in candidates)


@lru_cache(maxsize=1)
def _collision_geometry(table_id):
    from tools.portable_collision_geometry import load
    exported = load()
    if exported is not None:
        if table_id != 'table1': raise ValueError('Only the preserved table1 collision model is exported')
        return exported['table1_boxes'], exported['robot_shapes']
    from pxr import Usd, UsdGeom, UsdPhysics
    if table_id != 'table1':
        raise ValueError('Height-aware work guard is verified only for USD table1')
    table_stage = Usd.Stage.Open(str(PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/scene.usd'))
    robot_stage = Usd.Stage.Open(str(PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/model_v_1_2_a.usd'))
    cache = UsdGeom.BBoxCache(0, ['default', 'proxy', 'render'], False, True)
    boxes = []
    for prim in table_stage.Traverse():
        if table_id not in str(prim.GetPath()) or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
            continue
        path = str(prim.GetPath())
        if not path.startswith('/World/Pantry/Collisions/'+table_id+'_') or not prim.IsA(UsdGeom.Cube):
            raise RuntimeError('Unexpected target-table collider: '+path)
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        boxes.append(dict(path=path, lo=np.array(bounds.GetMin()), hi=np.array(bounds.GetMax())))
    expected = {table_id+'_top'} | {table_id+'_leg'+str(i) for i in range(4)}
    if {b['path'].rsplit('/', 1)[-1] for b in boxes} != expected:
        raise RuntimeError('Target table must retain its separate top/four-leg colliders')
    shapes = []
    root = robot_stage.GetPrimAtPath('/RBY1_A_v1_2')
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
            continue
        kind = prim.GetTypeName()
        if kind not in ('Capsule', 'Cylinder'):
            raise RuntimeError('Unsupported robot collision primitive: '+str(prim.GetPath()))
        link = str(prim.GetPath()).split('/')[2]
        link_prim = robot_stage.GetPrimAtPath('/RBY1_A_v1_2/'+link)
        link_pose = np.array(UsdGeom.Xformable(link_prim).ComputeLocalToWorldTransform(0)).T
        pose = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T
        local = np.linalg.inv(link_pose)@pose
        if not np.allclose(local[:3,:3].T@local[:3,:3], np.eye(3), atol=1e-5):
            raise RuntimeError('Scaled robot collider needs explicit radius handling')
        axis = {'X': 0, 'Y': 1, 'Z': 2}[prim.GetAttribute('axis').Get()]
        half = float(prim.GetAttribute('height').Get())/2
        a = np.array([0., 0., 0., 1.]); b = a.copy()
        a[axis], b[axis] = -half, half
        shapes.append(dict(path=str(prim.GetPath()), link=link,
                           a=(local@a)[:3], b=(local@b)[:3],
                           radius=float(prim.GetAttribute('radius').Get()),
                           conservative_cylinder=(kind == 'Cylinder')))
    if not shapes:
        raise RuntimeError('No enabled robot collision geometry')
    return boxes, shapes


class TableWorkGuard:
    """Read-only, fail-closed table checks using the passed base pose and joints."""
    def __init__(self, m, table_id='table1', work_pose=None):
        if work_pose is None:
            raise ValueError('Explicit checked work pose is required')
        self.work_pose = np.asarray(work_pose, float)
        if self.work_pose.shape != (3,) or not np.all(np.isfinite(self.work_pose)):
            raise ValueError('Work pose must be finite [x,y,yaw]')
        self.initial_base = np.asarray(m.B, float).copy()
        self.table_id = table_id
        self.minimum_gap_m = .008
        self._boxes, self._shapes = _collision_geometry(table_id)
        # Reject stale static-table assumptions if the GUI moved a collider.
        from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
        live = read_sim_json('rby1_pantry_state.json', 'rby1-research-isaac61')
        observed = {o['prim_path']: o for o in live['obstacles']}
        for box in self._boxes:
            row = observed.get(box['path'])
            if row is None or not row.get('collision_enabled'):
                raise RuntimeError('Target-table live collision metadata absent')
            pose = np.array(row['world_pose']); half = np.abs(pose[:3,:3])@np.array(row['size_m'])/2
            if not (np.allclose(pose[:3,3]-half, box['lo'], atol=5e-4) and
                    np.allclose(pose[:3,3]+half, box['hi'], atol=5e-4)):
                raise RuntimeError('Target-table geometry changed; revalidate stance')
        self._links = ['base']+sorted({s['link'] for s in self._shapes}-{'base'})+['ee_right']
        self._indices = {name: i for i, name in enumerate(self._links)}
        self._dynamics = m.d
        self._joint_count = len(m.sdk.model.robot_joint_names)
        self._state = self._dynamics.make_state(self._links, m.sdk.model.robot_joint_names)
        self._tool = np.asarray(m.tool).copy()
        from tools.check_direct_ready_return import open_link_hulls
        self._hand_hulls = open_link_hulls()

    @property
    def target_table_xy_bounds(self):
        """A copy of the authored target-table projection; no other furniture."""
        return np.array([np.min([b['lo'][:2] for b in self._boxes], axis=0),
                         np.max([b['hi'][:2] for b in self._boxes], axis=0)])

    def target_table_map_mask(self, points, resolution=.05):
        """Identify only the target's raster projection for independent map tests.

        One cell of padding accounts for the native 5 cm occupancy raster.
        This is not an authorization to ignore those cells outside the checked
        work corridor, and check(B,q) must still pass for the physical table.
        """
        points = np.asarray(points, float)
        if points.ndim != 2 or points.shape[1] != 2 or not np.all(np.isfinite(points)):
            raise ValueError('Map points must be a finite N by 2 array')
        if not 0. < resolution <= .05+1e-9:
            raise ValueError('Only raster padding up to the verified 0.05m map resolution is allowed')
        lo, hi = self.target_table_xy_bounds
        return np.all((points >= lo-resolution-1e-6) &
                      (points <= hi+resolution+1e-6), axis=1)

    def allows_target_table_map_point(self, point, resolution=.05):
        point = np.asarray(point, float)
        if point.shape != (2,):
            raise ValueError('Map point must be [x,y]')
        return bool(self.target_table_map_mask(point[None,:], resolution)[0])

    def can_replace_map_check(self, B):
        """Narrow DEPART-only target-table corridor, never a TRANSIT exemption."""
        B = np.asarray(B, float)
        if B.shape != (4,4) or not np.all(np.isfinite(B)):
            return False
        yaw = math.atan2(B[1,0], B[0,0])
        error = math.atan2(math.sin(yaw-self.work_pose[2]), math.cos(yaw-self.work_pose[2]))
        x, y = B[:2,3]
        # Bounds stay in the central part of this specific table, well away
        # from its end legs and the lounge partition. Geometry remains checked.
        return bool(1.90 <= self.work_pose[0] <= 2.20 and 1.40 <= self.work_pose[1] <= 2.05
                    and abs(math.atan2(math.sin(self.work_pose[2]-math.pi), math.cos(self.work_pose[2]-math.pi))) < .03
                    # Exit at a pose whose complete oriented base footprint
                    # clears the table's raster edge. This must also hold when
                    # resuming with the robot already beneath the table lip.
                    and self.work_pose[0]-.015 <= x <= 2.17
                    and abs(y-self.work_pose[1]) <= .015 and abs(error) <= .03
                    and abs(B[2,3]) < .01 and B[2,2] > math.cos(.02))

    def check(self, B, q):
        B, q = np.asarray(B, float), np.asarray(q, float)
        if B.shape != (4,4) or q.shape != (self._joint_count,) or not (np.all(np.isfinite(B)) and np.all(np.isfinite(q))):
            raise RuntimeError('Invalid base/joint geometry for table work guard')
        self._state.set_q(q)
        self._dynamics.compute_forward_kinematics(self._state)
        poses = {name: B@np.array(self._dynamics.compute_transformation(self._state, 0, index))
                 for name, index in self._indices.items()}
        minimum = dict(gap_m=float('inf'), robot=None, obstacle=None)
        for shape in self._shapes:
            pose = poses[shape['link']]
            a = pose[:3,:3]@shape['a']+pose[:3,3]
            b = pose[:3,:3]@shape['b']+pose[:3,3]
            for box in self._boxes:
                gap = segment_box_distance(a, b, box['lo'], box['hi'])-shape['radius']
                if gap < minimum['gap_m']:
                    minimum = dict(gap_m=gap, robot=shape['path'], obstacle=box['path'])
        from tools.check_direct_ready_return import hull_box_separation
        tcp = poses['ee_right']@self._tool
        for name, points, normals, edges in self._hand_hulls:
            vertices = points@tcp[:3,:3].T+tcp[:3,3]
            for box in self._boxes:
                gap = hull_box_separation(vertices, normals@tcp[:3,:3].T,
                                          edges@tcp[:3,:3].T, box['lo'], box['hi'])
                if gap < minimum['gap_m']:
                    minimum = dict(gap_m=gap, robot='right_open_hand/'+name, obstacle=box['path'])
        if minimum['gap_m'] < self.minimum_gap_m:
            raise RuntimeError('Table work 3D clearance %.6fm < %.3fm: %s / %s' % (
                minimum['gap_m'], self.minimum_gap_m, minimum['robot'], minimum['obstacle']))
        return dict(passed=True, table_id=self.table_id, minimum_gap_m=minimum['gap_m'],
                    nearest_robot=minimum['robot'], nearest_obstacle=minimum['obstacle'],
                    required_gap_m=self.minimum_gap_m, right_hand_model='conservative_open_link_hulls',
                    cylinder_model='conservative_capsule_enclosure')
