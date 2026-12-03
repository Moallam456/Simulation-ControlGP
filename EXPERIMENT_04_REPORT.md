# Experiment 04 — Validation of the preferred Hermite configuration

## Question and preferred configuration

Does 50 ms planning with cubic Hermite at the 2 ms command period follow the true S-curve more closely, retain acceptable numerical behavior for the study, and reproduce the precomputed command using one active coefficient block? The hypotheses were tighter true-time tracking, small single-precision changes, and same-precision agreement between precomputed and active coefficients. The candidate keeps exact geometry, the current robot_ver2 analytical IK, S-curve settings, taught paths, and slope estimation. The production entry point retains 50 ms planning with linear interpolation.

All results below are MATLAB R2025b reference and command diagnostics. Physical acceptability remains open.

| Path | True-time RMS, linear → Hermite (mm) | True-time max, linear → Hermite (mm) | Hermite max seam (mm) | Float32 max joint delta (rad) | Float32 active / precomputed payload (B) |
| --- | ---: | ---: | ---: | ---: | ---: |
| line | 0.019434 → 0.001454 | 0.077603 → 0.003535 | 0.001704 | 1.92e-7 | 6044 / 17236 |
| arc | 0.023444 → 0.001455 | 0.079636 → 0.004084 | 0.001900 | 1.93e-7 | 6252 / 17844 |
| circle | 0.021316 → 0.001419 | 0.079239 → 0.004551 | 0.001656 | 2.74e-7 | 10672 / 30764 |
| multi | 0.023507 → 0.001525 | 0.079410 → 0.004058 | 0.003232 | 8.08e-7 | 22440 / 65132 |

The payload comparison retains the knot positions, velocities, and timestamps in both representations so both can return exact stored values at knots. The active total includes its cursor, start/duration and stop indices. Temporary arithmetic storage is separate. See the [preferred configuration CSV](evidence/experiment-04/comparison/preferred-configuration.csv) for the corresponding machine-readable values.

## Continuous S-curve reference

The generator now exports its seven constant-jerk phase starts, durations, and boundary states. For an archived profile, the evaluator replays the unchanged generator from its recorded normalized limits and verifies the phase durations. At requested time `t` within an active phase, `tau` is time since that phase began.

```matlab
s   = s0 + v0*tau + a0*tau^2/2 + j*tau^3/6;
sd  = v0 + a0*tau + j*tau^2/2;
sdd = a0 + j*tau;
```

Zero-duration phases are skipped. At an internal phase boundary the right-hand phase supplies jerk, while position, speed and acceleration agree on both sides. Endpoint progress is set exactly to zero or one, with zero speed and acceleration. The multi-segment evaluator selects the segment by its actual stop timestamps and starts the local clock there. Beyond the endpoint it holds the terminal pose. `L*sd` supplies tangential speed in m/s. Positions use direct line or exact circle evaluation. Orientation uses the original shortest rotation for line, path rotation plus leftover twist for arc and circle, and constant orientation for multi-segment.

All 40 archived commands were re-scored on their unchanged global 2 ms timestamps. No new IK or FK was needed for this comparison. The archived FK positions, rotations and Jacobian velocity constructed from common finite-difference joint velocities were scored against the continuous reference. The previous reference interpolated sampled progress across each planning interval. As a result, following the curved time law between those knots could register as an error against the sampled clock.

Hermite lowered true-time TCP maximum and RMS error in **17 of 20 paired cases**. The line, arc and circle tied at 2 ms, where command ticks coincide with stored IK positions or the terminal hold. The same 17 pairs improved for vector velocity RMS and maximum, orientation maximum, and cruise speed standard deviation. At 50 ms, vector velocity RMS was 1.14–1.38 mm/s for linear and 0.065–0.090 mm/s for Hermite. The continuous evaluator reproduced the stored geometric deviation sample by sample. The [corrected pairs](evidence/experiment-04/comparison/corrected-pairs.csv) retain both timing comparisons and the [corrected tracking figure](evidence/experiment-04/continuous_reference/continuous-tracking-50ms.png) shows their effect at 50 ms.

## Overshoot and reversals

Solving the Hermite velocity polynomial gives interior position extrema. The velocity quadratic also exposes peak motion opposite the interval secant. The analysis found **183 reversal intervals** across the cubic cases, representing 605 individual joint-interval flags. Of the 183, 79 touched an intended stop and 27 had a shortened interval. Those associations do not establish causation. Events and their endpoint positions, original and applied slopes, stationary times, stop distances, and associated TCP errors are in [events.csv](evidence/experiment-04/overshoot_analysis/events.csv). When an interval contained no command sample, the event table uses the nearest command and records the in-interval sample count as zero.

- The largest envelope overshoot, **2.1193×10⁻⁴ rad**, and opposite speed, **0.01755 rad/s**, occurred on full-circle J4 from 6.150 to 6.200 s at 50 ms. The extremum was at 6.1774 s, almost 3.90 s from the nearest stop, on a regular interval. The 18 successful extra IK probes show that the underlying joint curve turns inside the interval. The one-sided probe slopes were about +0.0277 and −0.0184 rad/s versus the original gradient estimates +0.0311 and −0.0176 rad/s. The largest cubic-to-probed-IK joint separation was 1.14×10⁻⁵ rad, and the window’s TCP seam maximum was 0.001295 mm. The knot envelope alone overstates this interpolation discrepancy.
- The selected near-stop multi-segment J3 case had a 6.96×10⁻⁶ rad envelope overshoot and 0.000629 rad/s opposite speed. All 19 direct IK points succeeded and the probes showed no reversal. This interval starts at 13.1231 s, an intended stop where the applied slope is zero. Its far-end gradient was −0.0152 rad/s versus about −0.0107 rad/s from the local probes. The data implicate the coarse endpoint slopes in combination with the stop constraint, without isolating either as the sole cause. Its cubic-to-probed-IK separation reached 2.80×10⁻⁵ rad and the window’s seam maximum was 0.001375 mm.
- The closest flagged reversal was about 0.235 ms from the terminal stop of the circle’s 2 ms plan, inside its shortened final interval. Its envelope overshoot was 1.68×10⁻¹⁰ rad. The largest acceleration jump (1.021 rad/s²) and common sampled jerk estimate (192.5 rad/s³) instead clustered around multi-segment J3 at 13.573 s on the 50 ms plan, about 0.45 s after the preceding stop. Continuous velocity still permits acceleration jumps and jerk impulses.

These two probe windows are diagnostic samples. They leave the original archives unchanged and do not classify every reversal. The [interval plots](evidence/experiment-04/overshoot_analysis/selected-joint-intervals.png) show the original knots, the two command curves, the diagnostic IK, and the extrema.

## Float32 validation

The same double IK knots and original gradient estimates supply both cases. The single case stores timestamps, joint positions and joint slopes as MATLAB `single`, then prepares and evaluates single arrays. The arithmetic audit checks the interval subtraction, coefficient and Horner intermediates, derivative numerators and powers, working state, and precomputed and evaluated array classes. Commands are converted to double at the independent FK and metric boundary. Joint overshoot margins are checked in double on the rounded coefficients. Rounding changed the selected interval at 172 ticks across the four cases and changed zero hold decisions. Each quantized knot and held endpoint reproduced its stored position.

| Path | Joint position max / RMS (rad) | Joint velocity max / RMS (rad/s) | Max knot / clock time rounding (µs) | Shortest interval (ms) |
| --- | ---: | ---: | ---: | ---: |
| line | 1.92e-7 / 2.69e-8 | 5.12e-6 / 7.04e-7 | 0.191 / 0.237 | 50.000 |
| arc | 1.93e-7 / 2.54e-8 | 3.87e-6 / 6.65e-7 | 0.191 / 0.237 | 49.895 |
| circle | 2.74e-7 / 3.87e-8 | 7.42e-6 / 9.61e-7 | 0.381 / 0.473 | 24.778 |
| multi | 8.08e-7 / 7.15e-8 | 1.65e-5 / 1.94e-6 | 0.900 / 0.946 | 36.068 |

The largest observed interval-duration change was 0.00371% on multi-segment. The largest change in maximum seam deviation from double was 1.70×10⁻⁵ mm, and the largest change in maximum true-time error was 6.57×10⁻⁵ mm, both for the circle. Single stop velocity residuals reached 7.87×10⁻¹⁰ rad/s, and one-sided velocity mismatch reached 1.49×10⁻⁷ rad/s. The minimum continuous provisional limit margin was about 1.635 rad. The [float32 metrics](evidence/experiment-04/float32_validation/float32-metrics.csv) include cruise speed, orientation and endpoint effects. These tests cover arithmetic behavior in MATLAB. STM32 compiler flags, fused operations and timestamps need independent comparison.

## Active interval storage and timing

On entering an interval the cursor advances through each crossed boundary, prepares the four normalized coefficients per joint from the neighboring knots and retains one coefficient block. During the tick it evaluates Horner position and, when requested, differentiates the same polynomial. It uses the actual interval durations and applies the same stored-value rule at exact knots and during the final hold. The synthetic test crosses three intervals in one tick. The real 50 ms cases cross at most one per tick.

For all four cases in both precisions, the active and precomputed evaluators had **zero observed differences** in position, velocity, acceleration and within-interval jerk on the command grid. The tests also verify every original knot, stop and cursor transition.

Float32 uses **96 B for the active coefficients alone**. On the multi-segment case the complete knot data were 22,308 B, active start and duration 8 B, estimated cursor 4 B, and optional stop indices 24 B. The active payload is 22,440 B excluding scratch. The corresponding precomputed representation retained 65,132 B. The illustrative arithmetic scratch is 112 B in float32, separate from the payload. MATLAB array sizes come from `whos`. These figures exclude object overhead, command buffers and controller storage.

Seven warmed repeats used 128 sampled intervals per timing trial. Float32 median interval preparation was **8.66–36.13 µs**, cached Horner position evaluation **1.23–5.24 µs**, and cursor advance plus preparation **8.78–35.34 µs**. The full active loop was **4.96–8.93 ms** for an entire trajectory, compared with **0.97–1.58 ms** for the vectorized evaluator. The latter uses available precomputed coefficients. The difference reflects MATLAB execution models as well as arithmetic costs. The [active timing](evidence/experiment-04/active_interval_evaluation/active-metrics.csv) and [memory CSV](evidence/experiment-04/active_interval_evaluation/active-memory.csv) include both precisions and variability.

## Verification and reproduction

All four new focused tests passed, along with all seven previous Hermite tests and all eight default regression groups, including the original nine metric tests. All four investigations passed. The continuous reference matched all 20 archived planning configurations within the existing 1e-12 planning tolerance and was independent of planning resolution. The regression suite again accepted all 864 planned IK samples across the four default trajectories. See [focused verification](evidence/experiment-04/comparison/focused-verification.csv), [prior Hermite tests](evidence/experiment-04/comparison/prior-hermite-verification.csv), and [default verification](evidence/experiment-04/comparison/default-verification.csv).

Run each investigation independently from the MATLAB project root. Use a new ID for repeats. The comparison command assumes all four investigations exist under the same ID.

```matlab
run_candidate_validation("continuous_reference","my_candidate_run");
run_candidate_validation("overshoot_analysis","my_candidate_run");
run_candidate_validation("float32_validation","my_candidate_run");
run_candidate_validation("active_interval_evaluation","my_candidate_run");
run_candidate_validation("comparison","my_candidate_run");
```

`run_candidate_validation("all","new_candidate_run")` runs the complete comparison. The archive loader points to the preserved Experiment 02 and 03 run IDs recorded in the run configuration. To run the focused tests separately, add `PerformanceEvaluation`, `PerformanceEvaluation/candidate_validation` and `Control/Trajectory/TimeScaling` to the MATLAB path, then run `runtests("PerformanceEvaluation/candidate_tests")`. The normal regression remains `start_performance("tests")`.

Raw data, per-trajectory benchmark samples, and full logs are under `performance-results/Experiment_04_CandidateValidation/r2025b_candidate_03/`. Earlier local attempts are retained. The first exposed numerical identity-rotation sensitivity, and the second exposed an empty endpoint assignment for interior-only circle queries. The verified archive includes the fixes.

## Files and responsibilities

- `Control/Trajectory/TimeScaling/sCurveTimeScaling.m` exports phase metadata. `evaluateSCurveReference.m`, `continuousCartesianReference.m`, `candidateReferenceMetrics.m` and `runContinuousReferenceStudy.m` implement and validate exact-time re-scoring.
- `PerformanceEvaluation/hermiteIntervalBounds.m` exposes the existing extrema and reversal analysis per joint and interval. `runOvershootStudy.m` locates events, gathers diagnostic IK, and exports the selected intervals.
- `candidateArchiveCase.m`, `candidateHermiteKnots.m`, `candidatePrecomputedCommands.m`, `auditCandidatePrecision.m` and `runFloat32Study.m` load the preferred archives, quantize, audit classes and compare FK metrics.
- `candidateActiveInterval.m`, `candidateActivePolynomial.m`, `advanceCandidateInterval.m`, `evaluateActiveHermite.m` and `runActiveIntervalStudy.m` implement and benchmark the active block and cursor. The above new helpers are in `PerformanceEvaluation/candidate_validation/`.
- `PerformanceEvaluation/candidate_tests/test_continuous_scurve.m` and `test_candidate_hermite.m` cover continuous phases, nonuniform intervals, terminal hold, multi-transition cursor behavior and timestamp coalescence. `run_candidate_validation.m` and `compareCandidateValidation.m` organize the run and the consolidated outputs. `evidence/experiment-04/` contains compact CSVs and two selected figures.

## Open questions for embedded validation

Confirm available trajectory RAM, stack, buffers, and command-loop cycle budget. Determine the tick source and absolute-time precision over longer executions, how off-grid stops and terminal holds are scheduled, and whether the compiler’s floating-point and FMA settings alter the commands. Check acceptable welding tolerances and actuator limits before interpreting the measured local turns or acceleration jumps as hardware acceptance results. The selected probes and model-level metrics inform that discussion rather than establishing a production setting.
