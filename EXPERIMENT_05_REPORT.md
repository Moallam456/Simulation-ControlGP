# Experiment 05 — Workspace robustness and embedded handover

## Scope and fixture coverage

The original entry point used four fixed demonstration paths. The optional taught-input interface now accepts a six-joint seed in radians and an N-by-3 array of base-frame TCP points in metres. The seed fixes the start TCP pose, so the first taught point must agree with that FK position. Lines take two points, circular trajectories take three, and multi-segment paths take three or more. Full circles optionally accept direction +1 or −1. The existing line orientation blend, arc orientation policy, full-circle fixed orientation and multi-segment fixed orientation apply to a seed’s tool pose. Each fixture supplies its exact inputs in [fixtures.json](evidence/experiment-05/fixtures.json).

The 24 candidate paths span six deterministic seeds with different positions, reach distances and tool orientations. Each of the four path types has six candidate fixtures. Line length, plane tilt, radius, arc sweep, full-circle direction, and stop spacing vary as appropriate. The six invalid requests exercise a distant target, a collinear arc, a repeated waypoint, an unsupported circle direction, an out-of-limit seed, and a short line whose full orientation change demands a discontinuous joint step. The runner attempted every fixture in order. A candidate designation indicates the expected input form and geometry, with feasibility evaluated along the path.

## Observed results

**19 of the 24 candidate paths generated references**. Five were rejected by the existing analytical IK checks, all six invalid requests were rejected as expected, and there were zero numerical verification failures. The successful paths used 1,170 IK knots and 28,526 command ticks. Their lengths ranged from 0.012 to 0.691 m and their start reaches from 1.142 to 1.432 m. Thirteen of 29 successful segments never reached the requested cruise speed.

| Path type | Generated / attempted | Unexpected planning rejection |
| --- | ---: | --- |
| Line | 6 / 6 | — |
| Arc | 4 / 6 | `arc-05` sample 13 and `arc-06` sample 7 hit the 0.10 rad continuity guard |
| Full circle | 4 / 6 | `circle-03` sample 67 hit the continuity guard and `circle-05` sample 65 had no reachable analytical branch |
| Multi-segment | 5 / 6 | `multi-05` sample 39 hit the continuity guard |

The deliberately distant target hit the same continuity guard during its approach. The microscopic line failed at sample 2 as intended. The other four invalid cases failed input validation. [The isolated `circle-03` probe](evidence/experiment-05/rejection-probe.csv) sampled six successive substeps inside the first failed interval. All six accepted, including the original failed timestamp, with at most 0.02050 rad per step. This identifies a sample-to-sample limitation over that interval. The original full-path rejection remains in the case record.

| Largest observed value among generated references | Case | Value |
| --- | --- | ---: |
| Planning FK position residual | `line-04` | 0.001286 mm |
| Command seam RMS / max | `circle-01` | 0.004122 / 0.010404 mm |
| True-time TCP RMS / max | `circle-01` | 0.006494 / 0.013863 mm |
| Command orientation max | `line-01` | 0.01145° |
| TCP speed error max | `circle-01` | 2.195 mm/s |
| Joint velocity / acceleration / estimated jerk peaks | `line-01` | 1.299 rad/s / 8.501 rad/s² / 1,172 rad/s³ |
| Envelope overshoot | `circle-01` | 0.0002124 rad |

All generated paths retained zero stored slopes at stops and kept positive continuous provisional joint-limit margins. The minimum margin was 0.8445 rad on `line-03`. The largest observed planning-knot joint step was 0.06429 rad. Float32 active playback payload ranged from **948 to 8,072 B**, including the knot array, 96 B coefficient block, and named metadata. It excludes arithmetic scratch and system memory.

The 19 generated cases yielded 63 collision-check poses. `line-05` had self-collision at one of its three checked poses. The remaining 18 showed no collision at their checked poses. This result illustrates the difference between a valid IK reference and a collision-reviewed trajectory.

[Case results](evidence/experiment-05/case-results.csv) hold the exact status and reason, first failed IK sample when applicable, and all measured metrics. The physical feasibility field remains unestablished for each case. The two rejection categories distinguish malformed inputs and unsupported candidate paths. Numerical verification failures, if present, are recorded separately.

## Measurement and limitations

The fixed study configuration is 50 ms planning, exact geometry, the original S-curve and analytical IK, then float32 active-interval Hermite at 2 ms. Existing gradient slopes and exact zero-slope playback stops are used. The runner verifies the endpoint and all stored stop knots, retains off-grid stops in the plan, and holds the terminal command. It scores timing against the continuous S-curve. Position and orientation come from independent FK on the emitted commands, and TCP speed uses the Jacobian and finite-difference joint velocity. The common joint velocity and acceleration estimates use MATLAB `gradient` on the command grid, followed by interval differences of acceleration for estimated jerk. Overshoot and reversal use the existing continuous Hermite extrema diagnostic on the stored float32 coefficients offline.

The Jacobian diagnostic uses the welding TCP geometric Jacobian and the matrix `[J_angular; J_linear / (1 m)]`. Its smallest singular value and condition number use the same length normalization for every case. Conditioning reflects the chosen scaling. It is a comparative indicator, with no singularity acceptance threshold. It was sampled at each successful planning knot. The [coverage and conditioning figure](evidence/experiment-05/workspace-and-conditioning.png) shows taught TCP points and relates worst observed condition to maximum true-time TCP error for generated references.

Collision checks used the existing model's self-collision utility on the first, middle and last command samples plus every exact stop pose, deduplicated by joint configuration. Rejected paths were unchecked. These checks cover the sampled collision geometry only. They leave the swept path, torch and station interactions, tracking, and physical clearances unresolved.

## Verification and reproduction

All five focused checks and all eight default regression groups passed in MATLAB R2025b, including the original nine metric tests. Default and explicitly taught versions of all four demonstrations reproduced the archived times, poses and IK positions exactly. See [verification summary](evidence/experiment-05/verification-summary.csv) and [demonstration deltas](evidence/experiment-05/demonstration-verification.csv).

Run `run_workspace_robustness("new_workspace_id")` from the MATLAB R2025b project root. The runner compares the original and explicitly taught versions of all four demonstrations with the archived Experiment 02 arrays, then evaluates the fixed fixtures automatically. Use a unique run ID for another run. Raw MAT arrays, exact condition histories, collision samples, failure diagnostics and logs are under `performance-results/Experiment_05_WorkspaceRobustness/r2025b_workspace_01/`. The normal regression command is `start_performance("tests")`.

To reuse a planner independently, call `planPositionBaseline(kind,settings,request)` with the project planner and evaluation paths loaded. The optional request has `startJoints_rad` and `points_m`, plus `direction` for a full circle. Initialize the first point from `tcpFK(request.startJoints_rad)`. The wrapper validates the taught data and passes it to the existing trajectory scripts. The original settings and demonstration behavior apply when the request is omitted.

## Follow-up

Worst scaled condition numbers ranged from 10.90 to 34.14 among generated references. The highest condition was `line-02`, while the highest true-time error was the small-radius `circle-01` at condition 16.21. The descriptive Spearman correlation between worst condition and max true-time error was -0.45 over the 19 successful cases. Geometry, duration, orientation changes and survivorship in this small fixture set confound that relationship.

Review the sampled self-collision on `line-05` and the unreachable portion of `circle-05` before considering controller trials. Investigate the continuity gate locally for the other rejected trajectories if they resemble taught paths needed by the team. The short `line-01` combines a small displacement with the legacy line orientation change and produced the highest joint derivative peaks. Use measured actuator limits and weld tolerances when deciding which short and highly curved fixtures to carry into hardware validation.

The [embedded handover](EMBEDDED_HANDOVER.md) documents playback data, timing, memory and the questions to resolve with the embedded teammate.
