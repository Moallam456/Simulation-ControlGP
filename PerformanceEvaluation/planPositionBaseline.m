function [plan,robot] = planPositionBaseline(kind,trajectoryEvaluationSettings)
%PLANPOSITIONBASELINE Run the existing position planners in a local workspace.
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
plan.settings.MaxConsecutiveJointIncrement_rad = 0.10;
plan.path = struct('type',kind,'startPoint',pPath(:,1).','endPoint',pPath(:,end).');
switch kind
    case {"arc","circle"}
        plan.path.center = arcInfo.center(:).';
        plan.path.normal = arcInfo.axis(:).';
        plan.path.sweep_rad = arcInfo.thetaTotal;
        plan.arc = arcInfo;
        if kind=="circle"
            plan.orientationSweep = orientationSweep;
            plan.path.startPoint = P1.';
            plan.path.endPoint = P1.';
        else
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
