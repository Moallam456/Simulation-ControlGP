function [plan,robot] = planPositionBaseline(kind,trajectoryEvaluationSettings,taughtRequest)
%PLANPOSITIONBASELINE Run the existing position planners in a local workspace.
% Optional taught request has startJoints_rad (1x6) and base-frame
% points_m (Nx3), including the start TCP position. Circles accept direction.
% Taught-path experiments may set settings.ContinuityThreshold_rad.
if nargin<3
    taughtRequest = [];
end
maxStep_rad = 0.10;
if ~isempty(taughtRequest)
    if isfield(trajectoryEvaluationSettings,'ContinuityThreshold_rad')
        maxStep_rad = trajectoryEvaluationSettings.ContinuityThreshold_rad;
    end
    [robot,tcpFK,solveSample] = loadTrajectoryRobot(maxStep_rad);
    taughtRequest = validateTaughtPath(string(kind),taughtRequest,robot,tcpFK);
    if isfield(taughtRequest,'rotations_base_tcp')
        plan = planOrientedTaughtPath(string(kind),trajectoryEvaluationSettings,taughtRequest,robot,solveSample);
        plan.settings.MaxConsecutiveJointIncrement_rad = maxStep_rad;
        plan.settings.PositionCommandPeriod = 0.002;
        return
    end
end
switch kind
    case "line"
        SingleSegmentTest_line;
    case "arc"
        SingleSegmentTest_arc;
    case "circle"
        SingleSegmentTest_fullcircle;
    case "multi"
        trajectoryPipelineArcLength;
    otherwise
        error('Performance:UnknownTrajectory','Unknown trajectory %s.',kind);
end
plan = struct('t',tGlobal(:),'intervals',diff(tGlobal(:)), ...
    'poseDesired',TPath,'pDesired',pPath.','q',qPath.', ...
    'tcpSpeed',tcpSpeedPath(:),'arcPosition',arcPositionPath(:), ...
    'segmentIndex',segmentIndexPath(:),'profiles',trajectoryProfiles, ...
    'ikAccepted',ikConverged(:),'ikIterations',ikIterations(:), ...
    'ikSeconds',ikSeconds(:),'planningSeconds',trajectoryPlanningSeconds, ...
    'startJoints',qStart(:).','arcGeometry',arcGeometryPath.', ...
    'rawGeometry',rawGeometryPath.');
plan.ikInfo = ikInfo(:);
plan.settings = trajectoryEvaluationSettings;
plan.settings.GeometryPointsPerSegment = numGeometryPointsPerSegment;
plan.settings.PositionCommandPeriod = 0.002;
plan.settings.MaxConsecutiveJointIncrement_rad = maxStep_rad;
plan.path = struct('type',kind,'startPoint',pPath(:,1).','endPoint',pPath(:,end).');
switch kind
    case {"arc","circle"}
        plan.path.center = arcInfo.center(:).';
        plan.path.normal = arcInfo.axis(:).';
        plan.path.sweep_rad = arcInfo.thetaTotal;
        plan.arc = arcInfo;
        plan.settings.GeometryMethod = "exact circular";
        if kind=="circle"
            plan.orientationSweep = orientationSweep;
            plan.taughtPoints = [P1 P2 P3];
            plan.path.startPoint = P1.';
            plan.path.endPoint = P1.';
        else
            plan.taughtPoints = [P_start P_mid P_end];
            plan.path.startPoint = P_start.';
            plan.path.endPoint = P_end.';
        end
        outward = pPath.'-plan.path.center;
        tangent = sign(arcInfo.thetaTotal)*cross(repmat(plan.path.normal,numSamples,1),outward,2);
        tangent = tangent./vecnorm(tangent,2,2);
    otherwise
        plan.waypoints = waypoints.';
        plan.path.startPoint = plan.waypoints(1,:);
        plan.path.endPoint = plan.waypoints(end,:);
        directions = diff(plan.waypoints);
        directions = directions./vecnorm(directions,2,2);
        tangent = directions(plan.segmentIndex,:);
        if kind == "multi"
            plan.path.type = "polyline";
            plan.path.vertices = plan.waypoints;
        end
end
plan.vDesired = tangent.*plan.tcpSpeed;
end
