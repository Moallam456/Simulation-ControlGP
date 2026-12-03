# Experiments 02 and 03 — Resolution and interpolation trade-offs

## Outcome

All **40 configurations** completed and passed in MATLAB R2025b. All seven Hermite mathematical tests and all eight [default regression groups](evidence/experiments-02-03/combined/full-suite.csv) passed, including the original nine metric tests. The default entry point still uses 50 ms planning and linear interpolation. The 50-to-2 ms linear sweep lowered maximum seam deviation on every trajectory. At matched planning periods cubic Hermite lowered maximum seam deviation in **17 of 20** pairs. The line, arc and circle tied at 2 ms, when the command grid already uses their original IK positions. The 2 ms multi-segment clocks differ at some waypoint boundaries. Its maximum seam deviation fell from 0.001329 mm to 0.001282 mm with Hermite.

[All 40 configurations](evidence/experiments-02-03/combined/combined.csv) include execution status, numerical and analytical derivatives, timing medians and ranges, and storage estimates. The [paired results](evidence/experiments-02-03/combined/paired.csv) compare the two methods on the same IK knots and clock.

## Accuracy for a given payload

For every trajectory the 50 ms cubic case used fewer float32 bytes than 20 ms linear and gave lower maximum seam error. Under these two objectives, the linear cases at 20, 10 and 5 ms were dominated for all four paths. The 2 ms linear multi-segment case was also dominated. The 2 ms cubic line, arc and circle were dominated by their 2 ms linear equivalents. This conclusion does not rank the methods by all engineering criteria.

| Trajectory | 20 ms linear max seam (mm) / float32 knot KiB | 50 ms cubic max seam (mm) / float32 knot KiB |
| --- | ---: | ---: |
| line | 0.003022 / 7.77 | 0.001704 / 5.79 |
| arc | 0.005706 / 8.04 | 0.001900 / 5.99 |
| circle | 0.006222 / 13.81 | 0.001656 / 10.31 |
| multi | 0.008934 / 29.31 | 0.003232 / 21.79 |

The [frontier CSV](evidence/experiments-02-03/combined/frontier.csv) uses maximum true seam error on the command grid and float32 position payload as its two objectives. Linear uses positions and knot time. Cubic uses positions, velocity and knot time with coefficients prepared on interval entry. A case is dominated in that comparison if a case on the same trajectory is at least as good in both measures and strictly better in one. This comparison leaves speed, derivative peaks, overshoot, timing variation and implementation complexity for separate review. Small numerical differences near the IK residual floor should be interpreted with care.

At 50 ms, numerical peak joint jerk fell from 2,965–5,896 rad/s³ to 62–192 rad/s³ across the four paths, and the reconstructed cruise and ramp speeds tracked the desired speed more closely. The cubic interpolator preserved continuous joint velocity to numerical precision, with a largest one-sided jump of 2.78×10⁻¹⁶ rad/s. Cubic acceleration still jumped by up to 1.021 rad/s². The 2 ms multi-segment case had a slightly higher finite-difference jerk peak with cubic. The [speed traces](evidence/experiments-02-03/combined/speed-and-velocity.png) and [joint derivatives](evidence/experiments-02-03/combined/joint-derivatives.png) illustrate the 50 ms cases.

Cubic position overshoot was at most 0.000212 rad, on the 50 ms circle. The continuous checks found intra-interval reversals, with no provisional limit violation. Maximum time-aligned TCP error increased in 16 pairs against the interpolated planner timing reference. At 50 ms that error was about 0.078–0.079 mm with cubic for all four paths. The reference uses linear interpolation of planner progress, so this metric favors agreement with the sampled timing reference and does not establish which method follows the original continuous S-curve timing better.

## Computational cost and memory

Median planning times rose from 0.25–1.39 s at 50 ms to 18.46–72.54 s at 2 ms across the paths. The 2 ms multi-segment median spent 72.36 s in IK, and the full planning timing range was 14.76 s. Cubic consumed the archived plans. Across the cases, median batch interpolation was 0.19–1.35 ms for linear and 0.32–3.63 ms for cubic. Median cached-interval evaluation was 2.08–13.95 μs for linear and 5.94–36.00 μs for cubic. Cubic coefficient preparation medians were 0.17–3.48 ms for entire plans. These are MATLAB timings on one host. The CSV records the ranges for every configuration.

The multi-segment example retained 10,682 commands at either resolution. Float64 doubles the payload of the float32 representation. The 2 ms multi-segment run had 10,683 planning knots, one more than the command count.

| Representation | 50 ms multi, float32 / float64 KiB | 2 ms multi, float32 / float64 KiB |
| --- | ---: | ---: |
| Position knots | 11.73 / 23.46 | 292.11 / 584.23 |
| Position and velocity knots | 21.79 / 43.57 | 542.50 / 1084.99 |
| Position, velocity and acceleration knots | 31.84 / 63.68 | 792.88 / 1585.76 |
| Precomputed cubic coefficients | 43.47 / 86.94 | 1084.89 / 2169.78 |
| Precomputed 2 ms position commands | 250.36 / 500.72 | 250.36 / 500.72 |

A streamed linear interval needs the two position records and its duration. On entry, a Hermite implementation can read the two position and velocity records, calculate normalized coefficients for six joints, then reuse those coefficients for all ticks in that interval. Evaluating positions uses one normalized progress value and three multiply-add steps per joint in Horner form. A precomputed-coefficient layout trades the entry calculations for higher memory consumption and potentially more data movement. A monotonic cursor can retain the active interval and advance at its boundary. A random time seek needs an index lookup, for example binary search on sorted knot times. An individual MATLAB timing with the index already supplied isolates one-point evaluation. Vectorized batch timings include array and interval-location costs.

The [memory CSV](evidence/experiments-02-03/combined/memory.csv) has all five representations, for both precisions, in bytes and KiB. The payload estimates exclude storage alignment, buffering, stack, other tasks, headers and integration overhead. Optional stop index bytes and actual MATLAB backing array bytes are reported separately. A fully precomputed uniform array has time implied by origin and period. Streaming, double buffering, and available contiguous memory are hardware design decisions.

## Discussion candidates

Discuss the 50 ms cubic cases as low-payload candidates, while considering the measured overshoot, acceleration jumps and timing-reference mismatch. The 5 ms cubic multi-segment case reached 0.0012823 mm maximum seam error with 217.09 KiB of float32 position/velocity knots, compared with 0.0013290 mm and 292.11 KiB for 2 ms linear. Dense linear remains a comparison point because it avoids between-knot overshoot and uses simpler arithmetic. Neither payload alone nor these MATLAB timings establish whether a case fits the embedded schedule.

Confirm the command tracking budget and acceptable joint speed/acceleration discontinuities for each weld, the allocated trajectory memory and buffer policy, and the cycle budget for interpolation, communication and safety logic. Measure the prepared and on-entry coefficient approaches with the embedded teammate’s real clock and scheduling. Check fixed-point or float32 numerical effects and actual controller behavior with short ending intervals and off-grid stops. The experiments leave the production configuration open.

## Reproduction

From the MATLAB R2025b project root:

```matlab
linear = run_planning_resolution("new_resolution_id");
cubic = run_cubic_hermite(linear, "new_hermite_id");
compare_resolution_interpolation(linear, cubic, "new_comparison_id");
```

The optional arguments of the resolution runner select paths and time periods. The combined runner expects all 20 matched pairs. Local archives retain the MAT data and timing logs. Reports for [Experiment 02](EXPERIMENT_02_REPORT.md) and [Experiment 03](EXPERIMENT_03_REPORT.md) describe the method and checks. The [accuracy versus memory figure](evidence/experiments-02-03/combined/accuracy-vs-memory.png) and [resolution comparison](evidence/experiments-02-03/combined/linear-vs-cubic-resolution.png) summarize the sweep.
