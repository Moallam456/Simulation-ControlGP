# Experiment 02 — Planning resolution

## Question and method

How much command-grid seam error can denser analytical IK remove, and what does it cost in planning time and storage? The hypothesis was that denser samples would reduce joint interpolation error at the cost of more IK calls and a larger knot array.

The experiment evaluates line, arc, full circle and multi-segment at 50, 20, 10, 5 and 2 ms. It calls the existing exact-geometry position planner and tests the active robot_ver2 analytical IK at each knot. Speed, tangential acceleration and jerk stay at 0.10 m/s, 0.25 m/s² and 1.00 m/s³. The taught configurations, orientation policies, 5 mm visualization spacing, and waypoint stops are fixed.

One global 2 ms clock starts at zero and ends at the first tick at or after the plan endpoint. A query after the endpoint receives the final IK position. A final planning interval may be shorter than the requested period. Each segment retains its exact stop timestamp, including when it falls between command ticks. The linear interpolator uses the actual neighboring knots, so an off-grid stop is recorded in `stops.csv` rather than added to the command clock. The sampled speed can differ from the zero tangential speed at a waypoint, particularly when a tick misses the planned stop.

True seam metrics use the existing geometric evaluator. For time-aligned TCP error, linear interpolation of planner progress supplies the aligned reference, with exact circle geometry evaluated at that progress. Time-aligned reference values can therefore depend on the planning resolution. For line and multi-segment the position reference uses interpolated Cartesian knots. Line orientation uses its corresponding shortest-path rotation at interpolated progress, and the other fixtures preserve constant orientation. The desired speed is the interpolated S-curve speed, with zero during the final hold.

## Verification and findings

All 20 cases passed and accepted **37,385 of 37,385 IK knots** across the 20 exported plans. The command-grid seam maxima fell as the planning period decreased in all four paths. The 2 ms multi-segment planner produced one more knot than command tick because local segment clocks include exact stops while the command grid stays global.

| Trajectory | IK knots, 50 → 2 ms | Command ticks | Max seam error, 50 → 2 ms (mm) | Planning median, 50 → 2 ms (s) |
| --- | ---: | ---: | ---: | ---: |
| line | 114 → 2826 | 2826 | 0.012249 → 0.001282 | 0.77 → 19.38 |
| arc | 118 → 2926 | 2926 | 0.030682 → 0.001282 | 0.25 → 18.46 |
| circle | 203 → 5039 | 5039 | 0.033905 → 0.001283 | 1.39 → 36.68 |
| multi | 429 → 10683 | 10682 | 0.049597 → 0.001329 | 0.87 → 72.54 |

At 2 ms the multi-segment planner took 72.54 s median with a 14.76 s range across three timings. The same trajectory’s float32 position-knot payload rose from 11.73 KiB at 50 ms to 292.11 KiB at 2 ms. Its fully precomputed command array is 250.36 KiB at either resolution because the terminal tick and tick count match. The smallest command seam errors cluster near the FK residual at the planning knots.

The planner checks finite data, strict timestamps, unique joins, stop conditions, tangential limits, original geometry and orientation, analytical solver success and tolerances, joint continuity and provisional joint limits. The command checks preserve the clock, shared knot positions and the final command. The export records all configurations, including failures. The experiment does not alter normal runner defaults.

## Timing, derivatives and memory

One unmeasured planner call per trajectory warms the planner and captures the geometry fixture. Per case, three measured planning runs provide a median and range. Planner clocks cover geometry, time scaling and IK, excluding robot import, command evaluation, FK metrics, animation and export. Nine warmed measurements separately time preparation, vectorized position evaluation, and one-point evaluation with the interval index supplied. They include MATLAB overhead and do not establish STM32 timing.

Both experiments use repeated MATLAB `gradient` on the same 2 ms command sequence, using one-sided endpoint differences, then `diff(qdd)./diff(t)` for interval jerk. This reports numerical quantities at the study’s resolution. Linear analytical velocity is constant on each interval and can jump at knots. The zero within-interval acceleration and jerk do not bound acceleration or jerk at the transitions. Numerical estimates include the command grid’s treatment of the final held point.

The [memory CSV](evidence/experiments-02-03/experiment-02/memory.csv) compares float32 and float64 payloads. For six joints, positions, positions/velocity and positions/velocity/acceleration use 7, 13 and 19 scalars per knot including one timestamp. Four cubic coefficients per joint plus interval start and duration use 26 scalars per interval. A uniform precomputed command table uses six scalars per tick with period/start supplied as metadata. The CSV reports optional 32-bit stop indices separately. MATLAB array bytes from `whos` measure named arrays rather than overhead or peak process memory. Cubic coefficient array sizes are estimated here and measured in Experiment 03.

## Files and reproduction

- `run_planning_resolution.m` runs the sweep through the existing planner.
- `PerformanceEvaluation/evaluatePositionBaseline.m` accepts a prepared plan for the experiment, retaining the existing planner verification and exports.
- `PerformanceEvaluation/verifyResolutionControls.m` compares the geometry, timing limits, stop times and orientation policy across resolutions.
- `PerformanceEvaluation/experimentRunFolder.m`, `experimentRow.m`, `evaluateCommandResolution.m`, `prepareLinearJointCommands.m`, `evaluateLinearJointCommands.m`, `resolutionMemoryTable.m` and `plotResolutionExperiment.m` handle case archives, common-clock evaluation, timing, memory and plots.

Run `run_planning_resolution("my_unique_id")` from the MATLAB project root. The optional second and third arguments select trajectories and periods. The full MATLAB R2025b archive is `performance-results/Experiment_02_PlanningResolution/r2025b_resolution_01/`. The versioned [summary](evidence/experiments-02-03/experiment-02/summary.csv) and [figure](evidence/experiments-02-03/experiment-02/resolution-tradeoffs.png) record compact results. The combined report discusses hardware constraints and candidates.
