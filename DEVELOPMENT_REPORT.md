# Development report

## Source and scope

The local checkout is `C:\GradProject\Simulation-ControlGP-performance` on `performance-evaluation-position-control`. Its upstream base is `robot-ver2-path-progress` at `462795a5f4c16a2f46e03c0c72eb369876eb3c80`. The latest `main` inspected was `bc7c41780155e4b5f344012148ae4d480573ccbc`. The branch tip adds a study guide to the velocity-command work. The newer commit on `main` adds actuator initialization and Simulink motor models. The workspace also contains a visible-admittance update based on joint velocity commands. These updates were reviewed and left outside this position-reference baseline. The existing repositories and remote branches were left intact.

## Changes

| Files | Purpose |
| --- | --- |
| `Control/Trajectory/Pipeline/SingleSegmentTest_{line,arc,fullcircle}.m` | Retain the original Cartesian geometry and analytical IK. Accept evaluation settings and capture the normalized profile, solver status, and elapsed time without launching the legacy plots in batch mode. |
| `Control/Trajectory/Pipeline/trajectoryPipelineArcLength.m`, `trajectoryPipelineArcLengthADLS.m` | Give the active multi-segment script an analytical-IK-appropriate name, preserve the old script entry point, and apply a separate S-curve on each of the five segments. |
| `Control/Trajectory/TimeScaling/sCurveTimeScaling.m` | Snap a near-coincident final grid point onto the exact end time to avoid a roundoff-sized final interval. |
| `Control/Trajectory/Testing/verifyRobotVer2TrajectoryIntegration.m` | Retain the line, arc, and circle comparisons. Validate multi-segment geometry against the old Cartesian fixture and calculate expected new timestamps independently from physical limits and segment lengths. |
| `Final_Architecture/validation/validate_robot_ver2.m` | Compare imported STL filenames case-insensitively for R2024b while retaining the expected mesh name, count, URI, rendering and model checks. |
| `PerformanceEvaluation/` | Copy the local framework and its original nine tests. Add the planner binding, independent reconstruction, exports and figures, hardware input adapter, interpolation diagnostic, and verification orchestration. Allow the copied demo to export to a supplied folder. No local V1.1 source was found. |
| `start_performance.m`, `START_HERE.md`, `.gitignore` | Add the root entry point, setup and interface documentation, and ignore rules for generated evidence and MATLAB preferences. |

## Architecture

The four active planners call `loadTrajectoryRobot`, which loads `Final_Architecture`'s `loadRobot("robot_ver2")` and delegates each pose to `robot.solveIK`. The sequential solver selects the nearest valid branch in raw joint coordinates and checks the existing 0.10 rad per-sample bound. The rigid-body tree already includes the fixed flange-to-welding-TCP transform. Independent FK and Jacobian reconstruction use that TCP frame directly.

The baseline keeps the original 0.10 m/s cruise speed, 0.25 m/s² tangential acceleration, 1.00 m/s³ tangential jerk, 0.05 s planner period, and 0.005 m arc-length spacing. Separate S-curves preserve exact stop waypoints and the original boundary deduplication. The previous multi-segment profile used trapezoids and had 404 samples. The new profile has 429 samples and adds 1.25 s of total duration for the same five geometric segments. The original full-circle orientation fixture already uses a constant orientation on robot_ver2, which the historical comparison reports as an adjusted sweep relative to the UR5 fixture.

The reference-only, preliminary Simulink, calibrated Simulink, and hardware workflows share the independent `pe.evaluate` interface. Cruise-speed accuracy is evaluated over the planned cruise window until a weld-enable channel becomes available. Joint derivative estimates use the measured planning intervals. The 2 ms diagnostic interpolates joints linearly and holds the endpoint until the next tick. It compares command FK with both the intended seam and the original sampled geometry.

## MATLAB R2024b baseline measurements

| Path | IK success | Duration (s) | Max timed FK position residual (mm) | Max intended seam deviation (mm) | Max sampled path deviation (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Line | 114/114 | 5.650 | 0.001283 | 0.001282 | 0.001282 |
| Arc | 118/118 | 5.850 | 0.001282 | 0.019499 | 0.001282 |
| Full circle | 203/203 | 10.075 | 0.001283 | 0.026360 | 0.001283 |
| Multi-segment | 429/429 | 21.360 | 0.001282 | 0.001282 | 0.001282 |

Across the 864 samples, the largest FK orientation residual was 0.000298° and the largest consecutive joint increment was 0.028214 rad. The nominal arc and circle references themselves deviate by up to 0.018660 mm and 0.025419 mm from the mathematical geometry because of polygonal sampling. The hypothetical 2 ms command-grid seam maxima were 0.012249 mm, 0.048683 mm, 0.058861 mm, and 0.049597 mm for line, arc, full circle, and multi respectively. Use the per-run CSVs for full precision, endpoint errors, speed statistics, derivative peaks, limit margins and timings.

## Verification evidence

MATLAB R2024b (24.2.0.2712019) passed the original **9 of 9** metric tests and all **8** verification groups. The synthetic demo returned the expected 2 mm tracking and geometry residual and zero speed error. Robot checks passed for topology, mesh import and rendering, inertial placement, model dynamics, analytical IK and TCP propagation. The analytical solver validated 4,018 branches across 627 FK-generated targets, with zero missing or invalid branches. The integration suite also rejected its unreachable TCP target as expected.

The S-curve checks verified five profile cases, exact start and end conditions, strictly increasing time and the continuous phase bounds. Each reference export passed the checks for finite data, unique segment joins, stop conditions, intended geometry, joint continuity, provisional joint limits and FK tolerance. Synthetic log and measurement fixtures exercised both Simulink source labels and the hardware adapter. The separate 2 ms diagnostic passed for all four trajectories. A line run with animation enabled created the playback figure and the Replay Motion control.

- [Baseline run status](performance-results/20261203_163331_592_all_tpcd871b3e_6cd0_44cc_bc20_e8dd3e2c7313/run-status.csv)
- [Final verification summary](performance-results/20261203_164134_021_tests_tp8ed8fd88_0866_4fa7_92eb_aa04cb5d8589/verification.csv)
- [Historical fixture regression](performance-results/20261203_164134_021_tests_tp8ed8fd88_0866_4fa7_92eb_aa04cb5d8589/robot_ver2_trajectory_integration.csv)
- [Reference validation and export statuses](performance-results/20261203_164134_021_tests_tp8ed8fd88_0866_4fa7_92eb_aa04cb5d8589/trajectory-exports.csv)
- [Separate 2 ms diagnostic](performance-results/20261203_164450_130_interpolation_tpf56ae66c_cd88_4537_8b2c_cab753204888/run-status.csv)
- [MATLAB acceptance log](matlab-acceptance.log)

During implementation, a run exposed an empty profile-struct initialization error and a verification run exposed a missing architecture path. Both were corrected. The original mesh check also rejected lowercase `.stl` names reported by R2024b even though the URDF mesh count, files and rendering were correct. The filename check still verifies the complete expected per-body name.

## Remaining integration and optimization studies

- The CAD-based TCP, ±180° software limits, inertial properties, and collision mesh approximations have different levels of validation. Compare them with physical measurements before drawing hardware conclusions. The URDF effort and velocity fields are placeholders.
- Import the teammate's position-controlled Simulink run once its signal names, reference clock, command interpolation and weld-enable status are confirmed. Record calibration provenance before comparing measured and simulated behavior.
- In a later study, quantify the circular seam and derivative errors as planning period and arc-length spacing vary. Evaluate exact circular sampling and compare position command interpolation against the actual controller.
- Once validated joint and actuator ratings are available, evaluate speed, acceleration and jerk settings with the same seam and metrics. Use hardware data to distinguish geometric, kinematic and tracking errors.
