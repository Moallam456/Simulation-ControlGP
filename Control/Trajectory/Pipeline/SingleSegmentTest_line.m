%% trajectoryPipelineArcLength_single
%
% SINGLE-SEGMENT CARTESIAN TRAJECTORY PIPELINE
% USING ARC-LENGTH PARAMETERIZATION
%
% Same architecture as the multi-segment script, but with exactly two
% waypoints (A and B) and therefore exactly one straight-line segment.
%
%   Cartesian waypoints (poses: position + orientation)
%          ↓
%   straight geometric segment
%          ↓
%   arc-length parameterization
%          ↓
%   segment-wise time scaling
%          ↓
%   timed Cartesian poses
%          ↓
%   sequential analytical IK
%          ↓
%        q(t)
%          ↓
%   independent FK validation
%          ↓
%   joint velocity / limits
%          ↓
%      animation

% The evaluation runner supplies settings in its local workspace.
if exist('trajectoryEvaluationSettings','var')
    trajectoryInteractive = false;
    trajectoryAnimate = trajectoryEvaluationSettings.Animate;
else
    clear;
    clc;
    close all;
    trajectoryInteractive = true;
    trajectoryAnimate = true;
end


%% ========================================================================
% 1. ROBOT
% =========================================================================

useTaughtPath = exist('taughtRequest','var') && ~isempty(taughtRequest);
if ~useTaughtPath
    [robot,tcpFK,solveSample] = loadTrajectoryRobot();
end
n = robot.structure.dof;


%% ========================================================================
% 2. VISUALIZATION MODEL
% =========================================================================

visualRobot = robot.model;
if trajectoryAnimate
    station     = environment.buildPreliminaryWeldingStation();
end


%% ========================================================================
% 3. STARTING CONFIGURATION
% =========================================================================

% The original 60-degree J3 seed runs out of continuous branches on this line.
qStart = deg2rad([
     30
    -45
     10
     20
    -30
     45
]);


%% ========================================================================
% 4. GET INITIAL TCP POSE
% =========================================================================

if useTaughtPath
    qStart = taughtRequest.startJoints_rad(:);
end

TStart    = tcpFK(qStart);
pA        = TStart(1:3,4);
RConstant = TStart(1:3,1:3);


%% ========================================================================
% 5. DEFINE TWO WAYPOINTS (ONE STRAIGHT SEGMENT)
% =========================================================================
%
% Waypoint A = current TCP position from FK(qStart).
% Waypoint B = A + a Cartesian displacement.

pB = pA + [
     0.50
     0.00
     0.00
];

waypoints     = [pA pB];
waypointNames = ["A";"B"];


if useTaughtPath
    waypoints = taughtRequest.points_m.';
end

numWaypoints = size(waypoints,2);   % = 2
numSegments  = numWaypoints - 1;    % = 1


%% ========================================================================
% 5b. DEFINE WAYPOINT ORIENTATIONS  <<<<<<<<<< EDIT THIS BLOCK >>>>>>>>>>
% =========================================================================
%
% R_A must equal RConstant so that the very first IK sample matches qStart.
% R_B is defined relative to RConstant through a ZYX Euler rotation.
% Change the three deg2rad(...) values below to set the end orientation.

R_A = RConstant;
R_B = RConstant * eulZYX_local( deg2rad(  15), deg2rad(  15), deg2rad(  15) );

% Stack and convert to quaternions (do not edit below).
R_waypoints   = cat(3, R_A, R_B);
quatWaypoints = zeros(4, numWaypoints);

for i = 1:numWaypoints
    quatWaypoints(:,i) = rotm2quat_custom(R_waypoints(:,:,i));
end

% Sanity print.
fprintf('\nWaypoint orientations (yaw, pitch, roll in deg):\n');
for i = 1:numWaypoints
    e = rotm2eulZYX_local(R_waypoints(:,:,i));
    fprintf('  %s : yaw=%7.2f  pitch=%7.2f  roll=%7.2f\n', ...
        waypointNames(i), rad2deg(e(1)), rad2deg(e(2)), rad2deg(e(3)));
end


%% ========================================================================
% 6. PATH + TRAJECTORY SETTINGS
% =========================================================================

numGeometryPointsPerSegment = 100;
arcLengthSpacing            = 0.005;   % [m]
desiredTCPSpeed             = 0.10;    % [m/s]
desiredTCPAccel             = 0.25;    % [m/s^2]
desiredTCPJerk              = 1.00;    % [m/s^3]
dt                          = 0.05;    % [s]


if ~trajectoryInteractive
    desiredTCPSpeed = trajectoryEvaluationSettings.Speed;
    desiredTCPAccel = trajectoryEvaluationSettings.Acceleration;
    desiredTCPJerk = trajectoryEvaluationSettings.Jerk;
    dt = trajectoryEvaluationSettings.PlanningPeriod;
    arcLengthSpacing = trajectoryEvaluationSettings.ArcLengthSpacing;
end
trajectoryPlanningClock = tic;
trajectoryProfiles = struct('info',{},'length',{},'time',{},'progress',{}, ...
    'speed',{},'acceleration',{},'jerk',{});

%% ========================================================================
% 7. GLOBAL STORAGE
% =========================================================================

TPath    = zeros(4,4,0);
pPath    = zeros(3,0);
quatPath = zeros(4,0);

tGlobal          = [];
tcpSpeedPath     = [];
arcPositionPath  = [];
segmentIndexPath = [];

rawGeometryPath = zeros(3,0);
arcGeometryPath = zeros(3,0);

currentGlobalTime      = 0;
currentGlobalArcLength = 0;


%% ========================================================================
% 8. GENERATE + ARC-LENGTH PARAMETERIZE + TIME-SCALE THE SEGMENT
% =========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf(' SINGLE-SEGMENT ARC-LENGTH CARTESIAN TRAJECTORY PIPELINE\n');
fprintf('============================================================\n');

segment = 1;   % only one segment

pStartSegment = waypoints(:,segment);
pEndSegment   = waypoints(:,segment+1);

% A. Raw geometric line ------------------------------------------------
rawSegment = generateLineWaypoints( ...
    pStartSegment, pEndSegment, numGeometryPointsPerSegment);

% B. Arc-length parameterization ---------------------------------------
[arcSegment, lOriginal, lArc] = ...
    arcLengthParameterize(rawSegment,arcLengthSpacing);

segmentLength = lOriginal(end);

if segmentLength <= eps
    error('Segment %s -> %s has zero length.', ...
        waypointNames(segment), waypointNames(segment+1));
end

% C. Normalized limits -------------------------------------------------
%
% The S-curve time scaling operates on normalized path coordinate s:
%
%       0 <= s <= 1
%
% Therefore:
%
%   sDotMax   = vMax / L
%   sDDotMax  = aMax / L
%   sDDDotMax = jMax / L
%
% where L is the physical path length.

sDotMax   = desiredTCPSpeed / segmentLength;
sDDotMax  = desiredTCPAccel / segmentLength;
sDDDotMax = desiredTCPJerk / segmentLength;

% D. S-curve time scaling ----------------------------------------------
[tSegment, sSegment, sDotSegment, sDDotSegment, sDDDotSegment, profileInfo] = ...
    sCurveTimeScaling(sDotMax, sDDotMax, sDDDotMax, dt);

trajectoryProfiles(segment) = struct('info',profileInfo,'length',segmentLength, ...
    'time',currentGlobalTime+tSegment(:),'progress',sSegment(:), ...
    'speed',segmentLength*sDotSegment(:),'acceleration',segmentLength*sDDotSegment(:), ...
    'jerk',segmentLength*sDDDotSegment(:));

tSegment      = tSegment(:).';
sSegment      = sSegment(:).';
sDotSegment   = sDotSegment(:).';
sDDotSegment  = sDDotSegment(:).';
sDDDotSegment = sDDDotSegment(:).';

% D.5. Orientation SLERP over the same s(t) ----------------------------
quatStartSegment = quatWaypoints(:,segment);
quatEndSegment   = quatWaypoints(:,segment+1);

quatSegment = zeros(4,numel(sSegment));
for k = 1:numel(sSegment)
    quatSegment(:,k) = quatSlerp_custom( ...
        quatStartSegment, quatEndSegment, sSegment(k));
end

% E. Physical arc length ----------------------------------------------
lTimed          = segmentLength * sSegment;
tcpSpeedSegment = segmentLength * sDotSegment;

% F. Cartesian position p(l(t)) ---------------------------------------
pSegment = zeros(3,numel(lTimed));
for axisIndex = 1:3
    pSegment(axisIndex,:) = interp1( ...
        lArc, arcSegment(axisIndex,:), lTimed, 'linear');
end

% G. Cartesian pose ---------------------------------------------------
numberOfSegmentSamples = numel(tSegment);
TSegment = zeros(4,4,numberOfSegmentSamples);

for k = 1:numberOfSegmentSamples
    T = eye(4);
    T(1:3,1:3) = quat2rotm_custom(quatSegment(:,k));
    T(1:3,4)   = pSegment(:,k);
    TSegment(:,:,k) = T;
end

% H. Global arc length -----------------------------------------------
lGlobalSegment = currentGlobalArcLength + lTimed;

% I. Local -> global time --------------------------------------------
tSegmentGlobal = currentGlobalTime + tSegment;

% J. Append to global storage ----------------------------------------
TPath    = cat(3,TPath,TSegment);
pPath    = [pPath    pSegment];
quatPath = [quatPath quatSegment];

tGlobal          = [tGlobal tSegmentGlobal];
tcpSpeedPath     = [tcpSpeedPath tcpSpeedSegment];
arcPositionPath  = [arcPositionPath lGlobalSegment];
segmentIndexPath = [segmentIndexPath segment*ones(1,numel(tSegment))];

% K. Geometry for plots ----------------------------------------------
rawGeometryPath = rawSegment;
arcGeometryPath = arcSegment;

% L. Console summary -------------------------------------------------
fprintf( ...
    ['Segment %s -> %s | L = %.4f m | Raw = %d pts | ' ...
     'Arc = %d pts | Profile = %-11s | T = %.3f s | ' ...
     'Peak TCP = %.4f m/s\n'], ...
    waypointNames(segment), waypointNames(segment+1), ...
    segmentLength, size(rawSegment,2), size(arcSegment,2), ...
    profileInfo.type, profileInfo.T, max(tcpSpeedSegment));

currentGlobalTime      = currentGlobalTime + profileInfo.T;
currentGlobalArcLength = currentGlobalArcLength + segmentLength;
%% ========================================================================
% 9. COMPLETE TRAJECTORY INFORMATION
% =========================================================================

numSamples      = numel(tGlobal);
totalPathLength = currentGlobalArcLength;

fprintf('------------------------------------------------------------\n');
fprintf('Segments:                 %d\n',numSegments);
fprintf('Total trajectory samples: %d\n',numSamples);
fprintf('Total path length:        %.4f m\n',totalPathLength);
fprintf('Total duration:           %.3f s\n',tGlobal(end));
fprintf('Requested TCP speed:      %.4f m/s\n',desiredTCPSpeed);
fprintf('Arc-length spacing:       %.4f m\n',arcLengthSpacing);
fprintf('============================================================\n');


trajectoryGeometrySeconds = toc(trajectoryPlanningClock);
if trajectoryInteractive

%% ========================================================================
% 10. ARC-LENGTH GEOMETRY VISUALIZATION
% =========================================================================

figure;
plot3(rawGeometryPath(1,:),rawGeometryPath(2,:),rawGeometryPath(3,:), ...
    '--','LineWidth',1.0);
hold on;
plot3(arcGeometryPath(1,:),arcGeometryPath(2,:),arcGeometryPath(3,:), ...
    '.','MarkerSize',10);
plot3(waypoints(1,:),waypoints(2,:),waypoints(3,:), ...
    'o','MarkerSize',8,'LineWidth',1.5);

for i = 1:numWaypoints
    text(waypoints(1,i),waypoints(2,i),waypoints(3,i), ...
        "  " + waypointNames(i));
end

grid on; axis equal;
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
legend('Raw geometric samples','Arc-length-resampled geometry', ...
    'User waypoints','Location','best');
title('Geometry Before and After Arc-Length Parameterization');


%% ========================================================================
% 11. TCP SPEED
% =========================================================================

figure;
plot(tGlobal,tcpSpeedPath,'LineWidth',1.5); hold on;
yline(desiredTCPSpeed,'--','Desired TCP cruise speed');
grid on;
xlabel('Time [s]'); ylabel('TCP Speed [m/s]');
title('TCP Speed Along Segment');


%% ========================================================================
% 12. CUMULATIVE PHYSICAL ARC LENGTH
% =========================================================================

figure;
plot(tGlobal,arcPositionPath,'LineWidth',1.5);
grid on;
xlabel('Time [s]'); ylabel('Cumulative Arc Length [m]');
title('Physical Path Progress l(t)');


end % legacy setup plots

%% ========================================================================
% 13. SEQUENTIAL ANALYTICAL IK
% =========================================================================

qPath        = zeros(n,numSamples);
ikConverged  = false(1,numSamples);
ikIterations = zeros(1,numSamples);

qSeed = qStart;

fprintf('\n');
fprintf('============================================================\n');
fprintf(' SEQUENTIAL ANALYTICAL IK\n');
fprintf('============================================================\n');

ikSeconds = nan(1,numSamples);
ikInfo = cell(1,numSamples);
trajectoryIKClock = tic;
for k = 1:numSamples
    sampleIKClock = tic;

    [qSolution,info] = solveSample(TPath(:,:,k),qSeed);
    ikSeconds(k) = toc(sampleIKClock);
    ikInfo{k} = info;

    ikConverged(k)  = info.success;
    ikIterations(k) = info.iterations;

    if ~info.success
        fprintf('\nIK FAILURE\n----------\n');
        fprintf('Global sample: %d / %d\n',k,numSamples);
        fprintf('Position error:    %.3e m\n',info.positionError);
        fprintf('Orientation error: %.3e rad\n',info.orientationError);
        if trajectoryInteractive
            error('TrajectoryIK:SampleFailed','Analytical IK failed at sample %d: %s',k,info.message);
        end
        qPath(:,k:end) = NaN;
        break;
    end

    qPath(:,k) = qSolution;
    qSeed      = qSolution;

end

fprintf('Successful IK samples: %d / %d\n',sum(ikConverged),numSamples);
fprintf('============================================================\n');


trajectoryPlanningSeconds = trajectoryGeometrySeconds + toc(trajectoryIKClock);
if trajectoryInteractive

%% ========================================================================
% 14. INDEPENDENT FK VALIDATION
% =========================================================================

positionError    = zeros(1,numSamples);
orientationError = zeros(1,numSamples);
pAchieved        = zeros(3,numSamples);

for k = 1:numSamples

    TAchieved = tcpFK(qPath(:,k));
    pAchieved(:,k) = TAchieved(1:3,4);

    positionError(k) = norm(TPath(1:3,4,k) - TAchieved(1:3,4));

    orientationError(k) = rotationError( ...
        TPath(1:3,1:3,k), TAchieved(1:3,1:3));

end

fprintf('\n');
fprintf('============================================================\n');
fprintf(' INDEPENDENT FK VALIDATION\n');
fprintf('============================================================\n');
fprintf('Maximum position error:    %.3e m\n',max(positionError));
fprintf('Maximum orientation error: %.3e rad\n',max(orientationError));
fprintf('Analytical IK iterations:  %d\n',max(ikIterations));
fprintf('============================================================\n');


%% ========================================================================
% 15. JOINT VELOCITY + ACCELERATION
% =========================================================================

qDot  = zeros(size(qPath));
qDDot = zeros(size(qPath));

for joint = 1:n
    qDot(joint,:)  = gradient(qPath(joint,:), tGlobal);
    qDDot(joint,:) = gradient(qDot(joint,:), tGlobal);
end

%% ========================================================================
% 15b. EXPORT ROBOT_VER2 MATLAB RESULTS
% =========================================================================

sampleIndex = (0:numSamples-1).';

exportData = [ ...
    sampleIndex, ...
    tGlobal(:), ...
    sSegment(:), ...
    sDotSegment(:), ...
    sDDotSegment(:), ...
    sDDDotSegment(:), ...
    arcPositionPath(:), ...
    tcpSpeedPath(:), ...
    pPath(1,:).', ...
    pPath(2,:).', ...
    pPath(3,:).', ...
    quatPath(1,:).', ...
    quatPath(2,:).', ...
    quatPath(3,:).', ...
    quatPath(4,:).', ...
    qPath(1,:).', ...
    qPath(2,:).', ...
    qPath(3,:).', ...
    qPath(4,:).', ...
    qPath(5,:).', ...
    qPath(6,:).', ...
    qDot(1,:).', ...
    qDot(2,:).', ...
    qDot(3,:).', ...
    qDot(4,:).', ...
    qDot(5,:).', ...
    qDot(6,:).', ...
    positionError(:), ...
    orientationError(:), ...
    ikIterations(:) ...
];

variableNames = { ...
    'sample', ...
    'time', ...
    's', ...
    'sDot', ...
    'sDDot', ...
    'sDDDot', ...
    'arcLength', ...
    'tcpSpeed', ...
    'px', ...
    'py', ...
    'pz', ...
    'qw', ...
    'qx', ...
    'qy', ...
    'qz', ...
    'q1', ...
    'q2', ...
    'q3', ...
    'q4', ...
    'q5', ...
    'q6', ...
    'qd1', ...
    'qd2', ...
    'qd3', ...
    'qd4', ...
    'qd5', ...
    'qd6', ...
    'positionError', ...
    'orientationError', ...
    'ikIterations' ...
};

matlabTable = array2table( ...
    exportData, ...
    'VariableNames', variableNames);

scriptFolder = fileparts(mfilename('fullpath'));

matlabCSVPath = fullfile( ...
    scriptFolder, ...
    'single_segment_line_robot_ver2_matlab.csv');

writetable(matlabTable, matlabCSVPath);

fprintf('\n');
fprintf('============================================================\n');
fprintf(' ROBOT_VER2 MATLAB TRAJECTORY CSV EXPORTED\n');
fprintf('============================================================\n');
fprintf('%s\n', matlabCSVPath);
fprintf('Samples exported: %d\n', height(matlabTable));
fprintf('============================================================\n');

%% ========================================================================
% 16. JOINT LIMIT CHECKS
% =========================================================================

qMin = robot.params.joints.positionLimits(:,1);
qMax = robot.params.joints.positionLimits(:,2);

positionViolation = false(n,1);
for joint = 1:n
    positionViolation(joint) = ...
        any(qPath(joint,:) < qMin(joint)) || ...
        any(qPath(joint,:) > qMax(joint));
end

peakJointVelocity = max(abs(qDot),[],2);


%% ========================================================================
% 18. JOINT CONTINUITY SUMMARY
% =========================================================================

deltaQ       = diff(qPath,1,2);
maxJointStep = max(abs(deltaQ),[],2);

fprintf('\n');
fprintf('============================================================\n');
fprintf(' JOINT TRAJECTORY SUMMARY\n');
fprintf('============================================================\n');

for joint = 1:n
    fprintf(['J%d | peak vel %.4f rad/s | largest step %.4f deg | ' ...
             'position violation %d\n'], ...
        joint, peakJointVelocity(joint), ...
        rad2deg(maxJointStep(joint)), ...
        positionViolation(joint));
end

fprintf('============================================================\n');


%% ========================================================================
% 19. DESIRED VS ACHIEVED CARTESIAN PATH
% =========================================================================

figure;
plot3(pPath(1,:),pPath(2,:),pPath(3,:),'LineWidth',1.5); hold on;
plot3(pAchieved(1,:),pAchieved(2,:),pAchieved(3,:),'--','LineWidth',1.5);
plot3(waypoints(1,:),waypoints(2,:),waypoints(3,:),'o','MarkerSize',8);

grid on; axis equal;
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
legend('Desired','IK + FK achieved','Waypoints','Location','best');
title('Desired vs Achieved Straight-Line Trajectory');


%% ========================================================================
% 20. JOINT POSITION
% =========================================================================

figure;
plot(tGlobal, rad2deg(qPath.'),'LineWidth',1.2);
grid on;
xlabel('Time [s]'); ylabel('Joint angle [deg]');
legend('J1','J2','J3','J4','J5','J6','Location','best');
title('Joint Motion Along Segment');


%% ========================================================================
% 21. JOINT VELOCITY
% =========================================================================

figure;
plot(tGlobal, qDot.','LineWidth',1.2);
grid on;
xlabel('Time [s]'); ylabel('Joint velocity [rad/s]');
legend('J1','J2','J3','J4','J5','J6','Location','best');
title('Joint Velocity Along Segment');


%% ========================================================================
% 22. CONSECUTIVE JOINT CHANGES
% =========================================================================

figure;
plot(tGlobal(2:end), rad2deg(max(abs(diff(qPath,1,2)),[],1)), 'LineWidth',1.2);
grid on;
xlabel('Time [s]');
ylabel('Largest joint change [deg]');
title('Consecutive Joint Changes');


end % legacy FK checks, exports and plots
if trajectoryAnimate && all(ikConverged)

%% ========================================================================
% 23. ANIMATION
% =========================================================================

figure;
ax = axes;

show(visualRobot, qPath(:,1).', ...
    'Parent',ax,'FastUpdate',true,'PreservePlot',false, ...
    'Visuals','on','Collisions','off');

hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');

show(station.mountingPlane.object,'Parent',ax);
show(station.table.object,'Parent',ax);

plot3(ax, pPath(1,:),pPath(2,:),pPath(3,:),'LineWidth',2);
plot3(ax, waypoints(1,:),waypoints(2,:),waypoints(3,:), ...
    'o','MarkerSize',8);

for i = 1:numWaypoints
    text(ax, waypoints(1,i),waypoints(2,i),waypoints(3,i), ...
        "  " + waypointNames(i));
end

xlabel(ax,'X [m]'); ylabel(ax,'Y [m]'); zlabel(ax,'Z [m]');

playbackScale = 1;

playTrajectory(visualRobot, qPath, tGlobal, ax, playbackScale);

animationFigure = ancestor(ax,'figure');

uicontrol(animationFigure, ...
    'Style','pushbutton', ...
    'String','Replay Motion', ...
    'Units','normalized', ...
    'Position',[0.82 0.02 0.14 0.06], ...
    'FontSize',11, ...
    'Callback', @(~,~) replayTrajectory( ...
        visualRobot, qPath, tGlobal, playbackScale));


end % animation
if trajectoryInteractive

%% ========================================================================
% 24. FINAL RESULT
% =========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf(' SINGLE-SEGMENT ARC-LENGTH PIPELINE RESULT\n');
fprintf('============================================================\n');
fprintf('Cartesian segments:      %d\n',numSegments);
fprintf('Total path length:       %.4f m\n',totalPathLength);
fprintf('IK samples passed:       %d / %d\n',sum(ikConverged),numSamples);
fprintf('Max position error:      %.3e m\n',max(positionError));
fprintf('Max orientation error:   %.3e rad\n',max(orientationError));
fprintf('Joint position limits:   %s\n',passFail(~any(positionViolation)));
fprintf('Joint velocity limits:   not specified by the robot model\n');
fprintf('============================================================\n');


% ########################################################################
% #
% #  ALL LOCAL FUNCTIONS GO BELOW THIS LINE.
% #  Do NOT put any executable script code after this point.
% #
% ########################################################################


%% ========================================================================
% LOCAL FUNCTION — ELEMENTAL ROTATIONS
% =========================================================================

end % legacy summary

function R = rotx_local(a)
R = [1  0       0;
     0  cos(a) -sin(a);
     0  sin(a)  cos(a)];
end

function R = roty_local(a)
R = [ cos(a) 0 sin(a);
      0      1 0;
     -sin(a) 0 cos(a)];
end

function R = rotz_local(a)
R = [cos(a) -sin(a) 0;
     sin(a)  cos(a) 0;
     0       0      1];
end

function R = eulZYX_local(rz, ry, rx)
R = rotz_local(rz) * roty_local(ry) * rotx_local(rx);
end

function e = rotm2eulZYX_local(R)
sy = -R(3,1);
cy = sqrt(R(1,1)^2 + R(2,1)^2);
if cy > 1e-9
    rz = atan2(R(2,1), R(1,1));
    ry = atan2(sy,    cy     );
    rx = atan2(R(3,2), R(3,3));
else
    rz = 0;
    ry = atan2(sy, cy);
    rx = atan2(-R(2,3), R(2,2));
end
e = [rz; ry; rx];
end


%% ========================================================================
% LOCAL FUNCTION — ORIENTATION ERROR
% =========================================================================

function angle = rotationError(RTarget,RActual)
RRelative = RTarget * RActual';
c = (trace(RRelative)-1)/2;
c = max(-1,min(1,c));
angle = acos(c);
end


%% ========================================================================
% LOCAL FUNCTION — PASS / FAIL
% =========================================================================

function txt = passFail(tf)
if tf
    txt = 'PASS';
else
    txt = 'FAIL';
end
end


%% ========================================================================
% LOCAL FUNCTION — ANIMATION PLAYBACK
% =========================================================================

function playTrajectory(robotModel,qPath,t,ax,playbackScale)

numSamples = size(qPath,2);

for i = 1:numSamples
    show(robotModel, qPath(:,i).', ...
        'Parent',ax,'FastUpdate',true,'PreservePlot',false, ...
        'Visuals','on','Collisions','off');

    title(ax, sprintf('robot_ver2 Single-Segment Motion | t = %.2f / %.2f s', ...
        t(i), t(end)));

    drawnow;

    if i < numSamples
        pause(playbackScale * (t(i+1)-t(i)));
    end
end

end


%% ========================================================================
% LOCAL FUNCTION — ROTATION MATRIX -> QUATERNION
% =========================================================================

function q = rotm2quat_custom(R)

tr = R(1,1) + R(2,2) + R(3,3);

if tr > 0
    S = sqrt(tr + 1.0) * 2;
    w = 0.25 * S;
    x = (R(3,2) - R(2,3)) / S;
    y = (R(1,3) - R(3,1)) / S;
    z = (R(2,1) - R(1,2)) / S;

elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
    S = sqrt(1.0 + R(1,1) - R(2,2) - R(3,3)) * 2;
    w = (R(3,2) - R(2,3)) / S;
    x = 0.25 * S;
    y = (R(1,2) + R(2,1)) / S;
    z = (R(1,3) + R(3,1)) / S;

elseif R(2,2) > R(3,3)
    S = sqrt(1.0 + R(2,2) - R(1,1) - R(3,3)) * 2;
    w = (R(1,3) - R(3,1)) / S;
    x = (R(1,2) + R(2,1)) / S;
    y = 0.25 * S;
    z = (R(2,3) + R(3,2)) / S;

else
    S = sqrt(1.0 + R(3,3) - R(1,1) - R(2,2)) * 2;
    w = (R(2,1) - R(1,2)) / S;
    x = (R(1,3) + R(3,1)) / S;
    y = (R(2,3) + R(3,2)) / S;
    z = 0.25 * S;
end

q = quatNormalize_custom([w;x;y;z]);
end


%% ========================================================================
% LOCAL FUNCTION — QUATERNION -> ROTATION MATRIX
% =========================================================================

function R = quat2rotm_custom(q)

q = quatNormalize_custom(q);
w = q(1); x = q(2); y = q(3); z = q(4);

R = [
    1-2*(y^2+z^2),  2*(x*y - z*w),  2*(x*z + y*w);
    2*(x*y + z*w),  1-2*(x^2+z^2),  2*(y*z - x*w);
    2*(x*z - y*w),  2*(y*z + x*w),  1-2*(x^2+y^2)
];
end


%% ========================================================================
% LOCAL FUNCTION — QUATERNION NORMALIZATION
% =========================================================================

function qn = quatNormalize_custom(q)

nrm = sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);

if nrm < eps
    qn = [1;0;0;0];
else
    qn = q / nrm;
end
end


%% ========================================================================
% LOCAL FUNCTION — QUATERNION SLERP (SHORTEST PATH, HAND-ROLLED)
% =========================================================================

function qs = quatSlerp_custom(q0,q1,s)

q0 = quatNormalize_custom(q0);
q1 = quatNormalize_custom(q1);

dotProduct = q0(1)*q1(1) + q0(2)*q1(2) + q0(3)*q1(3) + q0(4)*q1(4);

if dotProduct < 0
    q1 = -q1;
    dotProduct = -dotProduct;
end

dotProduct = max(-1,min(1,dotProduct));

if dotProduct > 0.9995
    qs = q0 + s * (q1 - q0);
    qs = quatNormalize_custom(qs);
    return;
end

theta0 = acos(dotProduct);
theta  = theta0 * s;

q2 = q1 - q0 * dotProduct;
q2 = quatNormalize_custom(q2);

qs = q0 * cos(theta) + q2 * sin(theta);
end
%% ========================================================================
% LOCAL FUNCTION — SAFE REPLAY CALLBACK
% =========================================================================
% Looks up the axes dynamically so a stale captured handle can never be
% used. Bails out silently if the figure or axes has been destroyed.

function replayTrajectory(visualRobot, qPath, tGlobal, playbackScale)

    fig = gcbf;
    if isempty(fig) || ~isvalid(fig)
        return;
    end

    ax = findobj(fig, 'Type', 'axes');
    if isempty(ax) || ~isvalid(ax(1))
        return;
    end

    playTrajectory(visualRobot, qPath, tGlobal, ax(1), playbackScale);

end
