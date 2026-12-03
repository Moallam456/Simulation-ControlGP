# Experiment 03 — Cubic Hermite joint positions

## Question and method

Can cubic Hermite improve the 2 ms command path without increasing the number of IK knots? The hypothesis was that a shared interior slope would improve between-knot position accuracy and eliminate velocity jumps, with possible joint overshoot and added storage or arithmetic.

Experiment 03 reads Experiment 02’s archived plans for all four trajectories and five periods. It uses exactly the same IK positions, clock, reference, metrics and commanded position finite differences. Interior knot slopes come from the planner’s MATLAB `gradient(q,t)` estimates using actual knot timestamps. A copy of the slopes sets the two ends and each intermediate stopping waypoint to zero. The original plan and its derivatives remain intact.

For each duration `h=t1-t0` and `u=(t-t0)/h`, the normalized coefficients are `a=q0`, `b=h*v0`, `c=3*(q1-q0)-h*(2*v0+v1)`, and `d=2*(q0-q1)+h*(v0+v1)`. Position uses Horner evaluation. Analytical derivatives are `(b+2*c*u+3*d*u^2)/h`, `(2*c+6*d*u)/h^2` and `6*d/h^3`. Cubic evaluation uses the interval to the right at exact interior timestamps, and the interval to the left at the final timestamp. Positions and slopes reproduce the original endpoint values. The common run clamps times after the endpoint and sets held analytical derivatives to zero. Intervals with durations different from the nominal planner period use their own `h`.

Analytical velocity is continuous. Acceleration can jump at a knot, so the finite within-interval jerk is independent of any global jerk bound. All interval position extrema were checked using real roots of the velocity polynomial. The reported reversal count uses an opposite-direction speed above 1e-10 rad/s where the endpoint displacement exceeds 1e-10 rad, and detects motion larger than 1e-10 rad in an otherwise flat interval. The position commands are evaluated without clipping.

## Verification and findings

All **20 cubic cases** and **seven mathematical tests** passed. Shared clock knots reproduced the original IK positions. The largest velocity jump from direct one-sided polynomial evaluation was 2.78×10⁻¹⁶ rad/s. Stop slopes agreed with zero to 1.47×10⁻¹⁸ rad/s. The largest acceleration jump was 1.021 rad/s² (multi-segment at 50 ms). The largest finite within-interval jerk was 1604.1 rad/s³ (multi at 2 ms).

**50 ms planning, common 2 ms command clock**

| Trajectory | Max seam, linear → cubic (mm) | Max aligned position error, linear → cubic (mm) | FD peak joint jerk, linear → cubic (rad/s³) |
| --- | ---: | ---: | ---: |
| line | 0.012249 → 0.001704 | 0.012506 → 0.078217 | 3294.8 → 78.4 |
| arc | 0.030682 → 0.001900 | 0.030717 → 0.078892 | 2965.0 → 62.0 |
| circle | 0.033905 → 0.001656 | 0.033911 → 0.078984 | 5896.2 → 128.9 |
| multi | 0.049597 → 0.003232 | 0.050207 → 0.078805 | 5891.4 → 192.5 |

Hermite reduced max seam error in 17 cases. The other three tied at 2 ms, where the line, arc and circle command samples coincide with the original knots or the held endpoint. The 2 ms multi-segment case still has noncoincident clocks, and Hermite lowered its seam error while raising sampled joint jerk from 12.826 to 12.865 rad/s³. At the 50 ms setting, the time-aligned position error increased on every path. That metric compares to the common reference built from linearly interpolated planner progress. The result measures agreement with that sampled timing reference. It does not measure timing error against a continuously evaluated S-curve.

The largest joint envelope overshoot was 0.000212 rad on the 50 ms circle. Reversals appeared in 183 intervals across all 20 configurations, counting each affected interval once per case. There were no provisional joint-limit violations. The minimum continuous margin across all cases was 1.635 rad.

## Files and reproduction

- `run_cubic_hermite.m` runs the cubic cases against the frozen linear archive.
- `PerformanceEvaluation/cubicHermiteJointInterpolation.m`, `prepareHermiteJointCommands.m` and `evaluateHermiteJointCommands.m` implement and expose the position polynomial and analytical derivatives.
- `PerformanceEvaluation/hermiteIntervalBounds.m` checks continuous extrema, opposing motion, and derivative maxima. The common command evaluator exports those cubic bounds alongside the common numerical derivative metrics.
- `PerformanceEvaluation/experiment_tests/test_hermite_commands.m` contains the mathematical tests.

From the project root, run `run_cubic_hermite("performance-results/Experiment_02_PlanningResolution/r2025b_resolution_01","my_unique_id")`. The full run is `performance-results/Experiment_03_CubicHermite/r2025b_hermite_01/`. The [summary](evidence/experiments-02-03/experiment-03/summary.csv), [verification](evidence/experiments-02-03/experiment-03/verification.csv), and [memory CSV](evidence/experiments-02-03/experiment-03/memory.csv) provide compact evidence. The default linear interpolation remains available through the existing entry point.
