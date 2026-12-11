#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
cd "${RBY1_DIR}"
"${RBY1_PYTHON}" -m tools.build_gripper_model
if [[ -f assets/scenes/pantry/scenarios/02_two_table_objects.json ]]; then
    "${RBY1_PYTHON}" -m tools.build_two_table_objects
fi
if [[ -f assets/scenes/pantry/scenarios/03_sink_fruit_station.json ]]; then
    "${RBY1_PYTHON}" -m tools.build_sink_station
fi
if [[ -f assets/scenes/pantry/scenarios/04_cart_disposal_station.json ]]; then
    "${RBY1_PYTHON}" -m tools.build_cart_station
fi
RBY1_TOOL_ASSETS="${RBY1_DIR}/vendor/rby1-sim-isaac/assets/research_tools"
mkdir -p "${RBY1_TOOL_ASSETS}/dg3f_b"
mkdir -p "${RBY1_DIR}/vendor/rby1-sim-isaac/assets/research_environment/pantry"
cp assets/scenes/pantry/scenarios/01_can_to_box.json "${RBY1_DIR}/vendor/rby1-sim-isaac/assets/research_environment/pantry/scenario1.json"
cp assets/grippers/{mount_tools.py,physical_tools.py,furniture_contacts.py,hand_kinematics.py,force_sampling.py,pregrasp_marker.py,planning_scene_bridge.py,workcell_scene.py,workcell_grasp_markers.py,pantry_scene.py,pantry_occupancy.py,frozen_topdown_marker.py,live_pregrasp_marker.py,table_camera.py,table_camera_stream.py,rgbd_transport.py,head_camera.py,head_camera_stream.py,demo_view.py,demo_capture.py} "${RBY1_TOOL_ASSETS}/"
cp ros2_ws/src/rby1_mobile_manipulation/config/tool_frame.json "${RBY1_TOOL_ASSETS}/"
cp assets/grippers/sink_station.py "${RBY1_TOOL_ASSETS}/"
cp assets/grippers/cart_station.py "${RBY1_TOOL_ASSETS}/"
cp assets/grippers/episode_setup.py "${RBY1_TOOL_ASSETS}/"
cp assets/sensors/head_rgbd.json "${RBY1_TOOL_ASSETS}/"
cp -a assets/sensors/realsense_d455 "${RBY1_TOOL_ASSETS}/"
# Isaac Sim runs as a different user inside its container.
chmod -R a+rX "${RBY1_TOOL_ASSETS}/realsense_d455"
cp assets/grippers/dg3f_b/{dg3f_b.usda,mount.json,model_manifest.json,ready_pose.json,open_close.json} "${RBY1_TOOL_ASSETS}/dg3f_b/"
"${RBY1_PYTHON}" -c 'import json,os,pathlib; p=pathlib.Path("assets/grippers/dg3f_b/physics.json"); d=json.loads(p.read_text()); d["enabled"]=os.environ.get("RBY1_PHYSICAL_GRIPPERS","1" if d.get("enabled") else "0")=="1"; pathlib.Path("vendor/rby1-sim-isaac/assets/research_tools/dg3f_b/physics.json").write_text(json.dumps(d,indent=2))'

mkdir -p "${RBY1_TOOL_ASSETS}/dg3f_b/source/urdf"
cp assets/grippers/dg3f_b/source/urdf/dg3f_b.urdf "${RBY1_TOOL_ASSETS}/dg3f_b/source/urdf/"

# Install the workcell before World.reset, avoiding scene edits during a physics step.
"${RBY1_PYTHON}" - <<'PYHOOK'
from pathlib import Path
p=Path('vendor/rby1-sim-isaac/src/rby1_task.py')
s=p.read_text()
needle='self._research_tools = self._research_tool_module["mount"](scene.stage, self.robot_prim_path)'
hook='self._research_tool_module["mount_workcell"](scene.stage)'
if hook not in s:
    if needle not in s:raise RuntimeError('Research tool mount hook missing')
    p.write_text(s.replace(needle,needle+'\n            '+hook))
# Author the upper selection Xform at the same scenario start as the base.
s=p.read_text()
old='        self.rby_robot = RBY1Robot(\n            prim_path=self.robot_prim_path,\n            name="RBY1",\n            position=np.array([0.0, 0.0, 0.0]),\n            orientation=np.array([1.0, 0.0, 0.0, 0.0]),'
new='        start_position,start_orientation=(self._research_tool_module[\'robot_start_pose\']()\n            if os.path.isfile(tool_loader) else (np.zeros(3),np.array([1.,0.,0.,0.])))\n        self.rby_robot = RBY1Robot(\n            prim_path=self.robot_prim_path,\n            name="RBY1",\n            position=start_position,\n            orientation=start_orientation,'
if old in s:p.write_text(s.replace(old,new,1))
elif new not in s:raise RuntimeError('Robot start-pose constructor hook missing')


PYHOOK

mkdir -p "${RBY1_DIR}/vendor/rby1-sim-isaac/assets/research_environment"
cp "${RBY1_DIR}/ros2_ws/src/rby1_mobile_manipulation/config/workcell_grasp_preview.json" "${RBY1_DIR}/vendor/rby1-sim-isaac/assets/research_environment/grasp_preview_config.json"

# Apply physical finger effort control after SDK body efforts on every physics step.
"${RBY1_PYTHON}" - <<'PYPHYS'
from pathlib import Path
p=Path('vendor/rby1-sim-isaac/src/rby1_task.py');s=p.read_text()
needle='        self.robot.set_joint_efforts(self._compute_reordered_efforts())'
hook="        if self._research_tools and 'physics_step' in self._research_tool_module:\n            self._research_tool_module['physics_step'](self.robot)"
if hook not in s:
    if needle not in s:raise RuntimeError('SDK body effort hook missing')
    p.write_text(s.replace(needle,needle+'\n'+hook,1))
PYPHYS

# SDK body control must not write zero effort to independently actuated hand DOFs.
"${RBY1_PYTHON}" - <<'PYBODY'
from pathlib import Path
p=Path('vendor/rby1-sim-isaac/src/rby1_task.py');s=p.read_text()
old='        self.robot.set_joint_efforts(self._compute_reordered_efforts())'
new='        self.robot.set_joint_efforts(self._compute_reordered_efforts()[self.joint_indices], joint_indices=self.joint_indices)'
if old in s:p.write_text(s.replace(old,new,1))
elif new not in s:raise RuntimeError('SDK effort isolation hook missing')
PYBODY

# Publish the same measured frame snapshot into host-shared RAM (atomic replace).
"${RBY1_PYTHON}" - <<'PYSHARED'
from pathlib import Path
p=Path('vendor/rby1-sim-isaac/src/rby1_task.py');s=p.read_text()
needle='        os.replace(temporary, "/tmp/rby1_frame_snapshot.json")'
hook='        shared="/dev/shm/rby1_frame_snapshot.json"\n        with open(shared+".tmp","w") as stream:json.dump(snapshot,stream)\n        os.replace(shared+".tmp",shared)'
if hook not in s:
    if needle not in s:raise RuntimeError('Measured frame snapshot publisher missing')
    p.write_text(s.replace(needle,needle+'\n'+hook,1))
PYSHARED

# 50 Hz simulation pose snapshots match the host's 20 Hz control loop even below real time.
"${RBY1_PYTHON}" - <<'PYSNAPSHOT'
from pathlib import Path
p=Path('vendor/rby1-sim-isaac/src/rby1_task.py');s=p.read_text()
old='        if self.step_counter % 25 == 0:\n            self._apply_visual_goal_request()\n            self._write_frame_snapshot(simulation_time)'
new=old.replace('% 25','% 10')
if old in s:p.write_text(s.replace(old,new,1))
elif new not in s:raise RuntimeError('Frame telemetry cadence hook missing')
PYSNAPSHOT
