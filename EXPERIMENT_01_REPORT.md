# Experiment 01 — Exact Circular Geometry

## Research question and hypothesis

Does evaluating the mathematical circle at each planning sample reduce welding TCP seam error for the existing position-control pipeline? Exact evaluation should remove chord approximation from the Cartesian reference. Analytical IK residual and the geometric error from linear interpolation in joint space can still contribute independently.

## Method

The sampled baseline approximated arc length by summing chord lengths, resampled the resulting polyline, and linearly interpolated Cartesian positions along it. The exact implementation reuses the taught circle center `C`, radius `r`, in-plane unit vectors `e1` and `e2`, and signed sweep `thetaTotal`.

```matlab
L = r * abs(thetaTotal);
theta = thetaTotal * s;
p = C + r * (e1*cos(theta) + e2*sin(theta));
limits = [speed, acceleration, jerk] / L;
```

Here `s` is normalized S-curve progress. The signed sweep selects the direction through the intermediate taught point. The full circle repeats its first Cartesian position at the final sample. The sampled polyline is retained as a visualization and metric reference.

Both runs used MATLAB R2025b (25.2.0.2998904), the same robot and welding TCP, taught fixtures, initial joint angles, orientation interpolation, and IK. The planning period was 50 ms and the diagnostic grid was 2 ms with linear interpolation of joint positions. Limits stayed at 0.10 m/s, 0.25 m/s², and 1.00 m/s³. Both exported 5 mm visualization sampling. Line and multi-segment were controls.

## Results

| Metric | Arc sampled → exact | Full circle sampled → exact |
| --- | ---: | ---: |
| Max desired seam error (mm) | 0.018660440 → 8.327e-14 | 0.025418673 → 5.551e-14 |
| RMS timed FK position residual (mm) | 0.0012791128 → 0.0012791126 | 0.0012808967 → 0.0012808967 |
| Max timed FK position residual (mm) | 0.0012822172 → 0.0012822172 | 0.0012833246 → 0.0012833249 |
| RMS FK seam deviation (mm) | 0.016953017 → 0.0010988548 | 0.023067755 → 0.0010508938 |
| Max FK seam deviation (mm) | 0.019499375 → 0.0012822172 | 0.026360231 → 0.0012829228 |
| Max FK orientation residual (°) | 0.00029763418 → 0.00029763418 | 0.00029763418 → 0.00029763418 |
| RMS TCP speed error (mm/s) | 0.16958855 → 0.16763613 | 0.13956759 → 0.13525320 |
| Max TCP speed error (mm/s) | 0.44791552 → 0.43992991 | 0.62493180 → 0.62495391 |
| Mean cruise speed (mm/s) | 99.976288 → 99.983797 | 99.966354 → 99.981270 |
| Peak joint speed (rad/s) | 0.36781541 → 0.36785979 | 0.35260629 → 0.35263433 |
| Peak joint acceleration (rad/s²) | 0.94042441 → 0.94003993 | 1.7651114 → 1.7955786 |
| Peak estimated joint jerk (rad/s³) | 3.8804704 → 3.8796736 | 7.3011829 → 7.6326168 |
| Max 2 ms command-grid seam deviation (mm) | 0.048682970 → 0.030681882 | 0.058860865 → 0.033905398 |
| Planning elapsed time (s) | 0.85320490 → 0.94570550 | 1.5108394 → 1.2622846 |
| Trajectory duration (s) | 5.849862703 → 5.849895354 | 10.07468058 → 10.07477796 |
| Path length (m) | 0.5199862703 → 0.5199895354 | 0.9424680580 → 0.9424777961 |
| IK samples | 118 → 118 | 203 → 203 |
| IK success (%) | 100 → 100 | 100 → 100 |

The desired paths reached floating-point seam error. At the 50 ms planning knots, maximum FK seam error fell by **93.42%** for the arc and **95.13%** for the circle. The hypothetical 2 ms grid retained seam deviations of 0.030682 mm and 0.033905 mm, reductions of **36.98%** and **42.40%**. Timed IK residuals stayed near 0.00128 mm. The full circle’s peak speed error rose by 0.0000221 mm/s, and its estimated peak joint acceleration and jerk rose by 0.03047 rad/s² and 0.3314 rad/s³. Peak joint speed also rose slightly for both paths. The arc’s observed planning time rose by 0.0925 s, while the circle’s fell by 0.2486 s. One stopwatch observation cannot establish a repeatable runtime effect.

The full [comparison CSV](evidence/experiment-01/comparison.csv) records signed absolute changes and percentages for error metrics with a meaningful denominator. The [geometry comparison figure](evidence/experiment-01/geometry-comparison.png) shows planning-knot and 2 ms command-grid errors. Planning time excludes plotting and animation and is a single local MATLAB observation.

## Verification

Both R2025b runs passed all eight verification groups, including the original nine metric tests, synthetic demonstration, robot-model and TCP propagation checks, analytical IK checks, five S-curve cases, historical integration, and export validation. All 864 IK samples succeeded in each full run. The exact circular fixtures passed at the existing 1e-12 planning tolerance for the circle plane, radius, correct sweep, endpoints, and exact-length time grid. Their analytical IK, FK residual, joint continuity, and provisional limit tolerances were retained. The four exported control comparisons in [unchanged-controls.csv](evidence/experiment-01/unchanged-controls.csv) were exactly zero for time, desired position, joints and derivative deltas on line and multi-segment. Both circular fixtures preserved the configured orientation over normalized progress.

## Files changed

- `Control/Trajectory/Pipeline/SingleSegmentTest_arc.m` and `SingleSegmentTest_fullcircle.m` implement exact length and position evaluation while retaining the existing pose orientation logic.
- `Control/Trajectory/Testing/verifyExactCircularGeometry.m` and `verifyRobotVer2TrajectoryIntegration.m` verify taught endpoints, plane, sweep, length-based timing, orientation at normalized progress and the existing IK acceptance criteria.
- `PerformanceEvaluation/planPositionBaseline.m` records the geometry method and taught points. `evaluatePositionBaseline.m` checks circular references against the mathematical seam.
- `PerformanceEvaluation/compareExactCircularGeometry.m` compares archived runs, asserts control-trajectory stability, and exports the comparison. `START_HERE.md` describes the active circular method. `evidence/experiment-01/` contains compact CSVs, configuration and essential figures.

## Remaining limitations and provenance

The reference and hypothetical command-grid results characterize the position commands for these fixtures. The 2 ms experiment uses linear joint interpolation and a final-knot hold. Actual controller interpolation, tracking, actuator feasibility, and physical accuracy require separate evidence.

- Sampled R2025b baseline commit `0d466f0c470e74f422610329cb06240b07064d4d`.
- The exact-geometry revision is the commit that first adds this report. Resolve it with `git log --diff-filter=A -1 --format=%H -- EXPERIMENT_01_REPORT.md`. The local run also records both complete SHAs in `comparison/20261203_R2025b_01/revisions.txt`.
- Raw MAT files, verification logs, archives and full figures are local under `performance-results/Experiment_01_ExactGeometry/`. The `baseline/`, `exact_geometry/`, and `comparison/` folders share run ID `20261203_R2025b_01`. The versioned evidence is under `evidence/experiment-01/`.
