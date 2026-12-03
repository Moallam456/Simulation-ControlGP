# Start here

Open `C:\GradProject\Simulation-ControlGP-performance` as the current folder in MATLAB R2025b. Robotics System Toolbox is required for the reference runs. Simulink is required when importing a Simulink run.

```matlab
start_performance("tests")
start_performance("line")
start_performance("arc")
start_performance("circle")
start_performance("multi")
start_performance("all")
start_performance("interpolation")
```

Use `start_performance("line", Animate=true)` for playback. To supply experimental settings, use the name-value options `Speed`, `Acceleration`, `Jerk`, `PlanningPeriod`, and `ArcLengthSpacing`. The saved baseline uses 0.10 m/s, 0.25 m/s², 1.00 m/s³, 0.05 s, and 0.005 m respectively. The intended controller command period is 0.002 s. The interpolation experiment assumes linear interpolation between joint position knots and holds the final knot to the next command tick. The controller's interpolation behavior remains to be confirmed.

## Project structure

- `Final_Architecture/` supplies the URDF, rigid-body model, welding TCP, analytical IK, and validation tools.
- `Control/Trajectory/Pipeline/` contains the four position planners. The multi-segment planner applies an S-curve per line segment and stops at every waypoint. `trajectoryPipelineArcLengthADLS.m` is a compatibility entry point.
- `PerformanceEvaluation/+pe/` evaluates aligned reference, simulation, and measurement data. The project adapters and runner use the metrics package. The velocity-command implementation remains available under `Control/Trajectory/PathProgressPipeline/`.

## Reading the output

Each invocation creates a unique folder under `performance-results/`. Each trajectory saves a status, validation checks, `summary.csv`, `joints.csv`, `data.mat`, `plan.mat`, JSON configuration and robot metadata, source revision, and TCP and joint figures. An IK rejection saves the attempted plan, solver diagnostics, and failed-sample index. In the MAT export, `plan` contains original waypoints and profiles, desired poses, time intervals and IK data. `d` contains aligned reference and reconstruction channels and `r` contains metric results.

- FK position and orientation residuals compare like-timed poses at the configured welding TCP. The circular geometry metric compares against the finite mathematical arc or full circle. Sampled-geometry residuals compare against the planner's piecewise-linear arc-length waypoints. The circular planner evaluates timed positions and length analytically. The waypoint polyline remains available as a separate approximation. See [Experiment 01](EXPERIMENT_01_REPORT.md) for the sampled-to-exact comparison.
- Speed reconstruction uses the linear rows of the TCP Jacobian and the estimated joint velocity. The cruise metrics use intervals whose endpoints are both at planned cruise speed. The mask describes a provisional evaluation window because no weld-enable signal is available.
- Joint velocity and acceleration use repeated MATLAB `gradient` with the recorded timestamps and one-sided endpoint differences. Jerk uses `diff(qdd)./diff(t)` and is stored at interval midpoints. These derivative estimates are sensitive to planning intervals and boundary samples.
- The joint jump check uses the existing 0.10 rad consecutive-sample threshold. Joint margins use provisional ±180° software limits. The configured TCP is CAD-based, mass and inertia are preliminary model values, and URDF effort and velocity values are placeholders. Reference results do not establish actuator feasibility, physical tracking, or collision clearance along a trajectory.

## Use the same interface for future runs

The canonical struct uses strictly increasing time in seconds, `pDesired` and `pActual` as N-by-3 base-frame welding TCP coordinates in metres, the intended `path`, an execution `status`, and a `source`. Optional channels include 3-by-3-by-N aligned rotations, TCP velocity in m/s, and N-by-6 joint channels in radians and SI derivatives. See [the copied framework README](PerformanceEvaluation/README.md) for geometry definitions and log mapping.

```matlab
addpath("PerformanceEvaluation")
% cfg.source is "preliminary" or "calibrated".
% cfg.map maps canonical channel names to confirmed logsout signal names.
d = pe.fromSimulink(simOutput, reference, intendedPath, cfg);
r = pe.evaluate(d);

% Prepare aligned, timestamped measurements in the same frame and units.
d = pe.fromHardware(alignedMeasurements, intendedPath, "complete");
r = pe.evaluate(d);
```

The teammate's position-controlled model will supply actual controller commands, tracking data, and execution status when available. Confirm the clock, frame, channel map, welding window, and calibration provenance before comparing simulation and hardware runs.


## Resolution and interpolation experiments

Run the studies in MATLAB R2025b from the project root.

```matlab
linear = run_planning_resolution("my_resolution_run");
cubic = run_cubic_hermite(linear, "my_hermite_run");
compare_resolution_interpolation(linear, cubic, "my_comparison_run");
```

The cubic runner reads the archived IK plans from the linear run. Use new run IDs to retain previous results. See [the combined report](EXPERIMENTS_02_03_COMPARISON.md) for the findings and [the Experiment 02 report](EXPERIMENT_02_REPORT.md) for timing and memory definitions.
