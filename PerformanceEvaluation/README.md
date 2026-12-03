# Robot performance evaluation — starter release

Target: MATLAB R2024b. Core metrics use MATLAB; Simulink adapter requires Simulink; reference FK adapter requires Robotics System Toolbox. No model files are modified. This release is source-reviewed, not executed in MATLAB. Run the tests first.

## Quick start
Unzip, set MATLAB Current Folder to `PerformanceEvaluation`, then:
```matlab
results = run_tests();
r = run_demo();
```
Demo: a 100 mm line with a constant 2 mm offset and 50 mm/s speed. Expected tracking and geometric RMS/max 2 mm; speed RMS 0. New output folder under Results contains CSV, MAT and PNG. Synthetic evidence only.

## Integrate the revised position-controlled model
Keep this folder beside the testbench or add it to the MATLAB path. Run your model normally. Establish the planned Cartesian path independently of FK; do not derive desired and actual from the same joint data. Example for a straight line (replace example variables with actual planner outputs):
```matlab
addpath('C:/GP/PerformanceEvaluation');
ref.t = tPlan(:);             % N x 1, seconds
ref.pDesired = pPlan;          % N x 3, metres
ref.qDesired = qPlan;          % N x 6, radians
ref.qdDesired = qdPlan;        % optional
ref.vDesired = vPlan;          % optional, N x 3 m/s
ref.weldMask = weldingActive;  % optional logical N x 1, planned welding region
path = struct('type','line','startPoint',pPlan(1,:),'endPoint',pPlan(end,:));
cfg.source = 'preliminary';
cfg.status = 'unknown'; % change only using verified execution status
cfg.map = struct('pActual','tcp_position_m','tRef','t_ref');
% Add ONLY confirmed log names, e.g.:
% cfg.map.qActual = 'q_actual';
% cfg.map.qCommand = 'q_command';
% cfg.map.qdActual = 'qd_actual';
% cfg.map.vActual = 'tcp_velocity';
d = pe.fromSimulink(outTrajectory,ref,path,cfg);
r = pe.evaluate(d);
pe.export(r,d,'Results/LINE_001');
```
Inspect `outTrajectory.logsout.getElementNames` first. The old testbench analysis confirms `tcp_position_m` and `t_ref`; names/wiring of the revised model are not verified. If reference time equals simulation time, omit `tRef` mapping. Explicitly provide a held reference clock for endpoint dwell; no extrapolation is permitted. Adapter expects strictly increasing timeseries logs, common coverage, base-frame TCP, SI units. It resamples continuous channels linearly and held commands/reference clock with previous-value interpolation. For reference velocity during dwell, supply a correct zero-speed active reference rather than assuming the planner's value at a frozen intermediate waypoint. For rotations, supply already aligned 3x3xN matrices via cfg.RActual and cfg.RDesired (use rotation-aware interpolation upstream). Status is caller-supplied; verify against execution logs, not duration alone. No guessed zeros for missing metrics.

## Evaluate original trajectory independently
```matlab
% robot is a rigidBodyTree with DataFormat='row'; tcp is the actual tool frame name.
d = pe.fromReference(robot,tPlan,qPlan,pPlan,path,tcp,qdPlan,vPlan);
d.RDesired = RPlan; % 3x3xN, optional
r = pe.evaluate(d);
j = pe.planningMetrics(tPlan,qPlan,qdPlan,qddPlan,jointLimits); % limits 6x2 rad, or []
pe.export(r,d,'Results/REFERENCE_001');
writetable(j,'Results/REFERENCE_001/planning.csv');
```
Use dense samples including interpolation interiors; evaluate each proposed sampling/waypoint setting with identical geometry and speed. This is FK reconstruction, not physical tracking. `fromReference` assumes a successful complete planner output; do not call on rejected plans. MATLAB geometricJacobian uses angular-first order. Planning jerk is a finite-difference estimate, not a certified continuous bound. Joint limit margin is signed; negative means violation. Time and memory benchmarks and IK success/branch analysis are not yet automated.

## Geometry definitions
All in metres; row vectors. Line: type, startPoint, endPoint. Circle: type, center, normal, startPoint, endPoint (equal start for a closed circle). Arc: same plus signed sweep_rad relative to normal and start radial vector. Polyline: type, vertices (Nx3), endPoint. Polyline distance is global nearest segment, not a progress-constrained measure; do not use it to certify coverage or order. Exact mixed line/arc segment paths are not implemented; use individual segments or explicitly label a polyline approximation.

## Metric register / maturity
| Metric | Implementation | Interpretation |
|---|---|---|
| TCP active-reference RMS/max | evaluate | time-weighted RMS, observed maximum |
| Geometric RMS/max | pathDistance/evaluate | nearest finite path, not ISO AT |
| Endpoint error | evaluate | active target and intended endpoint separately |
| Orientation RMS/max | rotationError/evaluate | relative rotation, degrees |
| Speed RMS/max, weld mean/std | evaluate | speed magnitude; explicit weld mask |
| Joint tracking RMS/max | evaluate | no wrap across mechanical stops |
| Joint peaks, torque, work | evaluate | optional logged channels; signed net mechanical work |
| Position command deviation | evaluate | optional command minus desired |
| Clock lag | evaluate | elapsed-time difference, not communication latency |
| Pose accuracy/repeatability | poseMetrics | position only, output same units as input |
| Reference joint feasibility | planningMetrics | sampled peaks, estimated jerk, limit margin |

Missing optional channels omit metrics. Dynamic results must be labelled preliminary until parameters are identified and the model independently validated. Encoder-derived TCP is an estimate, not independent metrology. ISO 9283-inspired; no claim of compliance. Remaining work: repeated-path AT/RT, work/travel angle and standoff, exact mixed-segment geometry, settling events, collision/singularity checks, FK/IK benchmarking, uncertainty and hardware importer, batch optimization runner. No final acceptance thresholds chosen.

## Research references
- ISO 9283:1998, https://www.iso.org/standard/22244.html (pose accuracy and repeatability concepts; consult full standard for compliance).
- Lynch & Park, Modern Robotics, Chapters 4–6 and 9, https://modernrobotics.northwestern.edu/nu-gm-book-resource/ (FK, Jacobian, IK, trajectory generation).
- MathWorks signal logging, https://www.mathworks.com/help/simulink/ug/accessing-signal-logging-data.html.

## Handover checklist
- Run known-answer tests and demo; preserve output.
- Confirm revised model signal mapping, units, frames, clocks and completion states with teammate.
- Run first reference-only line and circle; compare against exact geometry.
- Run first preliminary position-controlled line; inspect all output and missing channels.
- Freeze test configurations and Git revisions before parameter sweeps.
- Repeat after parameter identification; separately validate with hardware.
