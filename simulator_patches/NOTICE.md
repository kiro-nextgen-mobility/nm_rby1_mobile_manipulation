# Simulator modification notice

Upstream: RainbowRobotics/rby1-sim-isaac,
revision `e2415548e5d6db712ecbff2074741b70261d0cbf`.

This directory distributes the RBY1 project's changes as patches against that
revision. This notice was added on 2026-12-11; that date is the notice date,
not a claim that all behavioral changes were first made on that day.

| Upstream file | Project changes represented by the cumulative patch |
| --- | --- |
| `src/rby1_robot.py` | Base-frame probe, contact-tool drive handling and scene-specific friction configuration. |
| `src/rby1_task.py` | Project scene and physical-hand hooks, frame/contact snapshots, reset and tool integration. |
| `src/simulation.py` | Scene queries and optional execution timing instrumentation. |
| `docker/run.sh` | Forward the project force-sampling environment setting. |

The three Python source files retain the upstream NVIDIA copyright and
Apache-2.0 SPDX headers. The Apache license is supplied at
`../LICENSES/Apache-2.0.txt`. Original source portions and context retain their
upstream terms. Project-authored additions are AGPL-3.0-only, with scope stated
in `../LICENSING.md`. No new license is granted to otherwise unlicensed upstream
files by this notice.

`pantry_demo.patch` is the cumulative installer input. The other patch files
describe individual earlier deltas; the source differences themselves identify
the modifications. They are not to be reapplied on top of the cumulative patch.
The patch bytes and application behavior are unchanged by this licensing update.

When conveying complete patched upstream source files, retain the original
copyright/license headers and cause each modified file to carry a prominent
modification notice and date, together with the applicable project license
notice. This source-patch distribution does not include or relicense the
manufacturer's complete Docker image, executable dependencies or asset pack.
