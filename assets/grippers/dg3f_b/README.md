# DG-3F-B · first mounting model

The default mode is a **visual-only mounting model**, with the project `relaxed_open` ready posture as the default.
The fingers can smoothly open and close as a visual animation. It adds no collision shapes, rigid bodies,
payload mass, actuators, SDK gripper driver, or calibrated grasp/TCP frame.

An optional articulated physical-contact mode is now available via `bash scripts/run_contact_sim.sh`.
It uses rigid links, torque-limited joint drives, convex-hull collisions and fixed wrist mounts.
See the [runtime setup](../../../docs/simulator/README.md). The visual-mode notes
below remain specific to the default mode.

## Model provenance

The unmodified `source/urdf` and `source/meshes` files are from
[Tesollo's DG-3F-B repository](https://github.com/tesollodelto/dg3f_b_ros2),
revision `ba1de39026b59b6e009479da2bcbbc08c5d54643`,
`dg3f_b_description`. The manufacturer's BSD-3-Clause license is preserved in
[source/LICENSE](source/LICENSE). This is the **B model**, not DG-3F-M.

`python -m tools.build_gripper_model` uses the source URDF and `ready_pose.json` forward
kinematics and each visual origin to generate `dg3f_b.usda`. STL dimensions and
URDF mesh scales are preserved in metres. The generated USD is ignored by Git;
`model_manifest.json` records its mesh count, triangle count and bounds.

## Mount provenance and limits

`mount.json` records the existing local dual-hand ROS configuration found in
`${HOME}/Downloads/d/rby1_ros2_ws/src/rby1-ros2`, revision `bb067d0`,
upstream `https://github.com/dongridong/rby1-ros2`:

- `rby1_description/urdf/rby1.urdf`: wrist to FT sensor translation `(0,0,-0.1087)` m.
- `rby1_description/urdf/rby1.urdf.xacro`: FT sensor to gripper translation
  `(0,0,-0.14)` m; left RPY `(0,3.14159,-5.7124)`, right RPY `(0,3.14159,5.7124)` rad.

The historical ROS-composed wrist-to-gripper translation is `(0,0,-0.2487)` m;
it is preserved as provenance and is no longer the active Isaac mount. RPY uses
`Rz(yaw) Ry(pitch) Rx(roll)`. These values are **existing configuration evidence**,
not physical measurements or a newly calibrated hardware mounting transform.
Both hands reference the manufacturer's same model with side-specific mounts.
The FT sensor and any mounting adapter are not newly modelled here.

## Run

`bash scripts/run_sdk_sim.sh` builds and mounts the visual models by default.
Use `RBY1_VISUAL_GRIPPERS=0 bash scripts/run_sdk_sim.sh` for the prior bare-wrist
scene. Stop the active SDK controller before restarting the simulator.

The active model is now a child of its wrist:
`/World/RBY1/link_{left,right}_arm_6/DG3FB`. With Fabric enabled, its transform
stack explicitly resets and a cached matrix op synchronizes from the live PhysX
wrist at 100 Hz. This avoids using stale USD wrist transforms. It is a visual
hierarchy and pose constraint, **not a PhysX fixed joint**.

The runtime frame snapshot includes `mounted_tools` (paths, local transforms,
world transforms, mesh counts and mounting mode). The SDK's existing virtual
`ee_right` remains unchanged. The controller now composes a model-derived fixed
`right_grasp_tcp` at the center between the open fingertip pads. See
[the frame and TCP contract](../../../docs/architecture/INTERFACES.md#좌표와-시각). Hardware calibration
and contact grasp tests remain outside this visual model.

## Default finger posture

`ready_pose.json` sets each finger's four joints to `(0, 0, 80, 15)` degrees.
This project-chosen visual posture raises the fingers and lightly curls their
tips, instead of the earlier flat zero-angle spread. It is not a manufacturer
home calibration or a command to hardware. The source URDF remains unchanged.
The manufacturer's first finger joint 2 has an inconsistent equal lower/upper
limit of -100 degrees, whereas its supplied open SRDF uses zero. We retain that
zero swivel angle for this visual model; physical limit reconciliation remains
necessary before introducing gripper actuation.

## Open / close only

From the project root, with the simulator playing:

```bash
.venv_ros/bin/python -m tools.gripper close
.venv_ros/bin/python -m tools.gripper open
.venv_ros/bin/python -m tools.gripper close --side both
.venv_ros/bin/python -m tools.gripper status
```

`--side` accepts `right` (default), `left` or `both`. Commands wait for the visual
transition to finish. `open_close.json` defines the closed posture (each finger's
flexion joints 3/4: 100°/25°) and speed (40°/s). Opening restores `ready_pose.json`.
The animation uses URDF FK to move existing mesh transforms. It adds no physics
or object interaction and sends no SDK arm/base or hardware gripper commands.
The simulator retains its original 24 robot DOFs. `grasp` here has not been
validated as an object pickup; this feature only opens and closes the fingers.

## Isaac flange alignment correction · 2026-10-20

The historical ROS mount left an axial visible gap of about 16.219 mm when used
with the pinned Isaac `model_v_1_2_a.usd`. The actual wrist visual ends at
`z=-0.1261000037193` m in `link_*_arm_6`; the gripper's nearest rear surface
was at `z=-0.1423189150402` m.

`mount.json` now explicitly uses the wrist-to-gripper translation
`(0,0,-0.2324810886791)` m while preserving the existing side rotations.
This aligns the model surfaces without adding an invented adapter mesh. The
original ROS FT/sensor offsets remain under `reference_ros_mount`.

This is a **visual alignment to this specific simulator asset**, not measured
hardware calibration or a recreation of the physical adapter/FT assembly. The
SDK virtual `ee_right` transform is unchanged. The current model-derived TCP uses this updated mount; later hardware TCP
calibration must reconcile the physical adapter dimensions.

`python -m verification.verify_gripper_flange` independently checks both models'
actual USD geometry, the wrist child paths and reset transform stacks.
