# RBY1 navigation reference servers

This package currently launches Jazzy Nav2 planner/controller servers and a read-only ROS simulator localization bridge. It does not open an SDK connection, own a control lease, implement `NavigateTransit`, or execute a two-can task. The SDK owner/reference adapter remains a separate integration step.

`environment/pixi.toml` and `pixi.lock` capture the tested ARM64 Nav2 environment. Install into a separate workspace, preserving the successful short-skill environment. The package builds with ament Python; an installed Thor copy and a local Humble build were checked on 2026-11-11. The provided server parameters target Jazzy, so the Humble package build does not imply a Humble Nav2 runtime test.

Start the installed package using the Nav2 environment and its package prefix:

```bash
ros2 launch rby1_navigation nav2_servers.launch.py \
  runtime_dir:=/absolute/new/navigation/runtime \
  map_dir:=/absolute/path/to/pantry_20261023 \
  source_clock_calibration:=/absolute/live/source_clock_calibration.json
```

The calibration file must be refreshed by the existing `source_clock_session`, not copied from an old run. The caller provides that session. Localization directly subscribes to `/rby1/sim/scene_state`; it does not depend on a task process's temporary gateway socket. It reuses the existing bounded relative-clock and monotonic freshness checks with the unchanged 0.5s limit. Only advancing source wall and simulation times create a new odometry/TF sample.

The bridge uses an explicit, hash-checked map/world registration, checks the saved raster anchors, and applies the 0.228m axle offset once. It publishes map→odom and odom→base_link. ROS timestamps use the local wall clock; original source timestamps and their bounded age remain in the diagnostic status. Measured velocity retains metres/radians per simulation second. It never publishes `/clock` or fabricates a new state when the source stops.

The Jazzy YAML preserves the existing footprint, 12cm planning padding, 85cm inflation, forward-only Dubin planner and regulated pure-pursuit parameters. Compatibility changes are the planner plugin spelling, progress-checker parameter name, explicit wall-clock operation and explicit internal `Twist` velocity type. The public `TwistStamped` and `NavigateTransit` contracts remain pending.

On shutdown, send SIGINT to the `ros2 launch` PID and let launch stop its children. Sending SIGINT to both the launcher and its entire process group can deliver duplicate interrupts. No gripper, rendering or SDK operation is part of this package's shutdown.

Detailed evidence and remaining integration work: `docs/architecture/THOR_NAVIGATION_20261111.md` in the repository.
