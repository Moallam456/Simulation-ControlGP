# Experiment 06 — Targeted trajectory feasibility investigation

This MATLAB R2025b study uses the Experiment 05 archive `r2025b_workspace_01` and investigates its five rejected paths plus the `line-05` collision fixture. The 50 ms records are preserved in [the six-case results](evidence/experiment-06/case-results.csv). The software trials kept the taught poses, analytical IK, desired TCP speed, S-curve and Hermite playback. The 0.10 rad continuity guard remains the default. Physical feasibility remains unestablished for all six.

## Continuity rejections

All four sequential probes reached the original failed timestamp with the existing guard and no local branch discontinuity required. None of the complete paths recovered at 10 or 5 ms. The values below are the minimum, over available branches, of the largest absolute joint increment at the original failed pose. The local peak is the largest joint increment on any of ten accepted 5 ms substeps.

| Case | Original rejection time and branches | Original minimum step / local peak | First rejection at 10 ms / 5 ms | Interpretation and next action |
| --- | --- | --- | --- | --- |
| `arc-05` | 0.600 s, 6 branches | 0.13724 / 0.01735 rad | 0.640 / 0.640 s, continuity | Coarse sampling explains the first failure. The scaled condition rose from 28.7 at the seed to 43.6 at the closest original branch. Inspect branch continuity around 0.640 s before any new planner trial. |
| `arc-06` | 0.300 s, 4 branches | 0.12268 / 0.01399 rad | 0.840 / 0.835 s, continuity | Coarse sampling explains the first failure. Local condition stayed near 10.8, so this interval offers little evidence of locally worsening conditioning. Review the separate later gate failure and local joint motion there. |
| `circle-03` | 3.300 s, 4 branches | 0.10911 / 0.01243 rad | 3.460 / 3.475 s, continuity | Coarse sampling explains the first failure. The closest branch condition was 131.5, up from 97.5 at the seed. This is consistent with increasing joint sensitivity. Examine the later region for a branch discontinuity or a sharp rise in required joint motion. |
| `multi-05` | 1.900 s, 8 branches | 0.10324 / 0.01559 rad | 1.920 / 1.915 s, analytical reachability | The first interval was traversable. Both full trials then hit the base-radius guard before branch enumeration. Review the required tool pose and reachability along that segment before considering any resampling. |

The closest branches at the four original failures retained 1.37–1.84 rad of provisional joint-limit margin. The later arc and circle rejections remain unresolved beyond the observed continuity failures. Position, orientation and velocity matched exactly at the combined knot times for all eight finer trials. Their proposed grids had 194–2,041 knots. With zero complete recoveries in the finer trials, full-trajectory joint speed, acceleration, estimated jerk, seam and time-aligned error, and active playback payload are unavailable. Absolute local joint steps and timing appear in the probe evidence and do not establish actuator feasibility.

The local success supports a future bounded adaptive-sampling investigation for the continuity guard. Any such study should preserve rejection at genuine pose reachability failures and check the resulting full-path joint dynamics against actual limits. The uniform refinements here offer no evidence that resampling alone would make any of these four paths executable.

## Experimental continuity parameter

For a taught-path experiment, set `trajectoryEvaluationSettings.ContinuityThreshold_rad` when calling `planPositionBaseline`. Omitting the field keeps the default at **0.10 rad per joint per consecutive IK sample**. The override applies only to that planner call. This is a provisional software safeguard. Relating consecutive joint motion to execution requires actuator speed and acceleration limits, controller timing and hardware validation.

The amended 50 ms sweep reuses each archived 0.10 rad rejection and checks that the implicit and explicit defaults reproduce its first failed pose. After the successful local dense probes, it tries 0.15, 0.20 and 0.25 rad in order and stops at the first complete IK result. All attempts preserve the exact 50 ms timestamp array, target poses and S-curve profiles. For every accepted interval exceeding 0.10 rad, independent sequential IK subdivides the interval into ten substeps under the default guard and compares the endpoint joints with the coarse solution. The endpoint comparison uses a `1e-8 rad` numerical tolerance for two analytical solves at the identical pose.

Recovered plans are checked with existing float32 active-interval Hermite playback at 2 ms, compared with the continuous Cartesian reference, and evaluated for joint derivatives and continuous provisional joint-limit margin. Sampled self-collision covers every recovered planning knot plus archived-style command checkpoints and every command tick inside a large-step interval. The comparable dense payload is the capacity implied by the actual finer time grids with the same stop count and metadata. A rejected dense run supplies no complete accuracy, dynamics or collision baseline.

### Threshold and velocity results

No threshold through **0.25 rad** produced a complete 50 ms plan. At 0.25 rad, `arc-05`, `arc-06` and `circle-03` still hit a later step guard. `multi-05` hit the same analytical base-radius guard as the finer trials. Independent IK matched the coarse endpoint branch in all **11 distinct accepted large-step intervals** across the 23 trial records. This supports continuity in those sampled intervals. The later arc and circle rejections remain unresolved.

For the velocity screen, the project-supplied catalogue ceilings are **18 rpm (1.885 rad/s)** for Joints 1–3 and **166 rpm (17.383 rad/s)** for Joints 4–6. Joint order, source attribution and hardware-unverified status are stored in [the reusable velocity-limit metadata](Final_Architecture/motor_models/jointVelocityLimits.json). The underlying catalogue document was unavailable in this checkout. These values are output velocity ceilings. Desired TCP speed remained 0.10 m/s and the original S-curve limits were retained.

Signed interval averages are joint displacement divided by elapsed planning time. Continuous peaks come from the endpoints and any interior velocity extremum of each float32 Hermite polynomial, using `hermiteIntervalBounds`. Utilization is the absolute continuous peak divided by the corresponding joint ceiling. The table reports each violating joint's prefix-wide maximum absolute interval average and continuous peak at the 0.25 rad trial. The final slope of each truncated prefix is estimated one-sided, so peak values near its endpoint depend on the available prefix.

| Case | First rejection at 0.25 rad | Joint over provisional limit | Max absolute average (rad/s) | Continuous peak (rad/s) | Peak utilization |
| --- | --- | --- | ---: | ---: | ---: |
| `arc-05` | 0.650 s, step guard | Joint 3 | 2.745 | 2.894 | 153.5% |
| `arc-06` | 0.600 s, step guard | Joint 1 | 1.758 | 1.920 | 101.9% |
| `circle-03` | 3.450 s, step guard | Joint 2 | 1.806 | 1.890 | 100.2% |
| `circle-03` | 3.450 s, step guard | Joint 3 | 3.109 | 3.327 | 176.5% |
| `multi-05` | 1.950 s, analytical reachability | Joint 1 | 2.065 | 2.209 | 117.2% |

At the original failed interval for `arc-06` and `circle-03`, continuous velocity utilization stayed below 100% for every joint after the threshold was widened, and dense IK matched the branch. The 0.10 rad guard alone explains those sampled original rejections. `arc-05` and `multi-05` had independently continuous branch motion at the original intervals and already exceeded a provisional joint velocity ceiling on the interval average. `arc-06` and `circle-03` exceeded velocity limits later in their partial plans. The catalogue check does not determine branch continuity.

Complete-trajectory accuracy, sampled collisions, joint acceleration and jerk were unavailable for this sweep because every path stopped during IK. There was no recovered 50 ms trajectory to compare with a completed finer trajectory. The same float32 data layout would require **2,196–10,792 B** at 50 ms, **10,204–53,224 B** at 10 ms, and **20,188–106,264 B** at 5 ms for these four paths. Those are capacity estimates from the actual knot counts and planned stops. They do not demonstrate memory savings for a feasible trajectory or preservation of its accuracy.

[Sweep attempts](evidence/experiment-06/threshold-attempts.csv) · [Large-interval branch and velocity checks](evidence/experiment-06/threshold-branch-checks.csv) · [Peak velocities by trial](evidence/experiment-06/threshold-velocity.csv) · [Payload estimates](evidence/experiment-06/threshold-payload-capacity.csv)

## Circle-05 analytical reachability

The 3.200 s target position was `[0.332198, -0.355551, 1.111603] m` in base coordinates. The requested rotation is recorded in the IK probe CSV. The solver rejected the target before enumerating base, wrist or elbow branches. Its projected flange radius after the axial wrist offset was 1.223 mm below the base-offset requirement `R_xy >= |yP|`. At the taught orientation, the 3.150 and 3.175 s samples yielded eight validated branches each. The 3.225 and 3.250 s samples yielded none and failed the same guard.

At the original failed TCP position, separate −30° rotations about the base X and Y axes each yielded eight FK- and limit-valid analytical branches. Neither passed continuity from the archived seed. The corresponding +30° probes still hit the radius guard. This isolates a position–orientation reachability constraint in the analytical model. The original rejection occurs before joint-limit and FK tolerance filtering. Retain the original rejection and review the tool orientation and placement against the actual task constraints before considering replanning. The alternate poses are diagnostic probes only.

## Line-05 sampled self-collision

The existing geometry check identified only `Link_3`–`Link_5`. It found collision at **31 of 112 planning knots** from 2.700 to 4.200 s, and **774 of 2,776 2 ms commands** from 2.682 to 4.228 s. The immediately flanking command samples at 2.680 and 4.230 s were clear. Both initial and terminal poses were clear. The affected samples span about 0.236–0.390 m from the start along the 0.49 m line. The same pair was found across both grids, consistent with overlap in the current collision meshes, and the result is present at planning knots as well as in playback.

Retain `line-05` as a negative fixture and block execution while the sampled collision remains. Review the collision geometry against measured link and tool geometry before assigning physical contact or clearance. [Pair counts](evidence/experiment-06/collision-pairs.csv) · [Time and path region](evidence/experiment-06/collision-regions.csv) · [Diagnostic figure](evidence/experiment-06/feasibility-diagnostics.png)

## Measurement and validation

The first failed pose and preceding accepted joints came from each archived plan. [IK probes](evidence/experiment-06/ik-probes.csv) record these poses and seeds, solver messages, and ten sequential substeps per continuity interval, stopping at the first rejection. The final substep uses the archived target after cross-checking it against the continuous reference. [Branch data](evidence/experiment-06/ik-branches.csv) include FK-validated, provisional-limit-valid analytical candidates, their nearest legal angle representations, six signed increments from the seed and their margins. The existing solver supplies all accept/reject and branch decisions. Conditioning uses the welding TCP geometric Jacobian with the linear rows divided by a 1 m reference length. Its SVD provides the smallest singular value and the condition number. It is model- and scaling-dependent. The [full-path attempts](evidence/experiment-06/planning-attempts.csv) compare Cartesian position, orientation and velocity from the original and finer continuous reference on the combined knot grids.

The collision check uses the existing URDF STL collision geometry and existing pair exclusions. MATLAB models these collision meshes as convex geometry. The sampled results are reproducible for that representation. Physical geometry, tooling, fixtures, tracking error and the swept motion between samples require separate validation.

Before execution, reject invalid taught inputs, poses with failed or discontinuous IK, unverified solution coverage or playback, provisional-limit crossings, and detected collisions. Require a completed collision review with validated models and the appropriate swept-motion and station checks. The joint-speed screen uses provisional catalogue ceilings. Execution requires confirmed actuator and controller limits for speed, acceleration and any applicable jerk bounds. Physical clearances, field tracking and tool tolerances require hardware and cell confirmation.

## Verification

All eight original focused checks and all seven threshold and velocity checks passed in MATLAB R2025b. The default regression passed before the amendments and was run once more against the final amended code. All eight final regression groups passed, including the nine metric tests. [Original focused checks](evidence/experiment-06/focused-verification.csv) · [Threshold and velocity checks](evidence/experiment-06/threshold-verification.csv) · [Final default regression](evidence/experiment-06/default-verification.csv)

## Reproduction

From the repository root in MATLAB R2025b, run `folder = run_trajectory_feasibility("new_run_id")` and then `run_threshold_feasibility(folder)` with the original Experiment 05 archive available locally. Both functions accept a custom archive location as the second argument. The raw Experiment 06 run is under `performance-results/Experiment_06_Feasibility/r2025b_feasibility_01/` and includes attempted plans, solver logs and every collision sample. The baseline regression command is `start_performance("tests")`.
