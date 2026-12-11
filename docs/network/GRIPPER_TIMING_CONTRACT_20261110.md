# Gripper timing fields · 2026-11-10

Success ACK keeps id/ok/action and adds top-level Unix-seconds numbers:

- gateway_forwarded_wall_time_unix: sampled inside container immediately after atomic os.replace of final /tmp/rby1_gripper_request.json. Returned to gateway worker and saved to durable ledger before physical ACK publication. Not Docker roundtrip completion time.
- physical_ack_wall_time_unix: only OPEN, sampled by existing consume_request immediately after target assignment; original simulator last_request value is preserved. This means target application, not completed finger movement.

Same-ID/same-payload duplicates do not write the simulator request and return the original enriched ACK/timestamps. Changed-payload ID reuse still fails. Unknown interrupted request outcomes are never replayed; no timestamp is fabricated if a receipt was lost. Existing legacy ledger ACKs without timing fields remain unchanged. The full gripper_state source JSON remains original, so gateway_forwarded timestamp is in ACK/ledger rather than injected into simulator last_request.

Implementation: tools/sim_gateway_forward.py (stdlib helper executed by /isaac-sim/kit/python/bin/python3); tools/sim_gateway.py; tools/sim_gateway_core.py; assets/grippers/physical_tools.py. Physical source exactly matches the user's attached physical_tools.py. All14 offline tests passed, including rename-before-timestamp ordering, durable first timestamp, immutable duplicate ACK, physical OPEN-only timestamp, and ACK-before-forward-receipt race. No real command or simulation reset performed for validation.

DEPLOYMENT: Source updated, currently running gateway and loaded Isaac module have NOT been restarted/reloaded. Activate with next coordinated fresh baseline and gateway restart. Do not claim fields physically verified before next trial. Existing speed/contact logic/8mm guard/0.15sim-s place dwell unchanged.

## First completed wired trace trial

Thor reports one completed short task with precomputed trajectory preparation and adaptive descent, no4x option. >50ms send-start gaps5→0, maximum74.27→44.04ms; DESCEND/LIFT/READY max21.17/21.38/21.16ms. One201ms approach control-loop gap while periodic sender continued10 sends. These are operator-reported logs; no video quality claim.

Local ledger confirms OPEN14802423-b8cb-4633-8fb5-6bfaeb49f1f9 forwarded1794289287.0715249, physical target applied1794289287.079966, difference8.4412ms. Thor reports request→ACK89.50ms, request→first stopped2.710s, total release3.003s. Source moving flag is ramp_error>0.01deg (command_positions vs target), NOT measured finger settling; actual position_error_deg is separate. Therefore do not label~2.62s after ACK purely network delay or measured physical settling. Need same-ID command ramp/actual error/contact and wall/sim timing before changing physical speed or readiness criterion. No extra robot commands executed for this analysis.

## Next source-side OPEN observation

Thor analysis: physical ACK→first stopped source timestamp2.609s, Thor ACK received→stopped received2.620s; original record lacks intermediate finger arrays/last moving=true state, so cannot separate ramp completion from measured tracking. Last contact before request and first no-contact after release only bracket separation. No speed or completion changes authorized by this analysis.

Added independent read-only tools/trace_gripper_open.py, running output runtime/gripper_open_source_20261110/. It does not issue ROS/SDK/Docker commands, does not restart simulator, and only records changed source gripper snapshots for future new OPEN physical ACK IDs. Retains20 previous source samples plus up to12s or0.3s after first right-hand moving=false. Records original publication/observer clocks, request ID, measured/command/target finger values, moving/position_error, joint velocities/pair names and contacts. Acquisition is bounded by existing source state rate; contact persistence and state sampling still limit exact separation timing. No old missing series can be reconstructed. One offline payload-preservation test passed. Source monitor intentionally excludes historical completed OPEN IDs from startup.

## Next baseline for source waveform comparison

SDK confirmed Enabled/Idle before restarting. Fresh run logs/readiness runtime/thor_open_trace_20261110/. Existing read-only OPEN tracer retained (runtime/gripper_open_source_20261110/), records future new physical OPEN UUIDs including initial pre-pick and release OPEN separately. No speed/contact/completion/dwell changes; retain wired path checks and same adaptive/precompute settings onThor. Compare source ramp completion, measured-to-command error, contact-release bracket, and Thor receipt for the release-specific UUID. New trace remains sampled by existing source publication rate, not physics contact-event precision. No extra local gripper command issued.
