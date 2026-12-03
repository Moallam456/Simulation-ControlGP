function status = evaluatePositionBaseline(kind,settings,folder,interpolation)
%EVALUATEPOSITIONBASELINE Reconstruct and evaluate planned position commands.
source = positionSource();
writeBaselineJson(fullfile(folder,'source.json'),source);
writeBaselineJson(fullfile(folder,'configuration.json'),settings);
[plan,robot] = planPositionBaseline(kind,settings);
properties = robotPositionProperties(robot);
writeBaselineJson(fullfile(folder,'configuration.json'),plan.settings);
writeBaselineJson(fullfile(folder,'robot.json'),properties);
save(fullfile(folder,'plan.mat'),'plan','source','properties');
firstFailure = find(~plan.ikAccepted,1);
if ~isempty(firstFailure)
    status = "IK_FAILURE";
    writelines(string(plan.ikInfo{firstFailure}.message),fullfile(folder,'error.txt'));
    writetable(table(numel(plan.t),sum(plan.ikAccepted),firstFailure, ...
        'VariableNames',{'Samples','IKSucceeded','FirstFailedSample'}),fullfile(folder,'validation.csv'));
    return
end

[qd,qdd] = estimateDerivatives(plan.t,plan.q);
jerk = diff(qdd)./plan.intervals;
jerkTime = plan.t(1:end-1)+plan.intervals/2;
tcp = char(robot.structure.frames.endEffector);
d = pe.fromReference(robot.model,plan.t,plan.q,plan.pDesired,plan.path,tcp,qd,plan.vDesired);
d.RDesired = plan.poseDesired(1:3,1:3,:);
d.qddActual = qdd;
d.weldMask = abs(plan.tcpSpeed-settings.Speed) <= settings.Speed*1e-9;
r = pe.evaluate(d);
r.joints = pe.planningMetrics(plan.t,plan.q,qd,qdd,robot.params.joints.positionLimits);
r.summary.Samples = numel(plan.t);
r.summary.IKSucceeded = sum(plan.ikAccepted);
r.summary.PlanningSeconds = plan.planningSeconds;
r.summary.IKExecutionSeconds = sum(plan.ikSeconds);
r.summary.MaxJointIncrement_rad = max(r.joints.MaxSampleIncrement_rad);
r.summary.MinProvisionalLimitMargin_rad = min(r.joints.MinLimitMargin_rad);
r.summary.RequestedCruiseSpeed_mm_s = 1000*settings.Speed;
if ismember('WeldMeanSpeed_mm_s',r.summary.Properties.VariableNames)
    r.summary.WeldCruiseBias_mm_s = r.summary.WeldMeanSpeed_mm_s-r.summary.RequestedCruiseSpeed_mm_s;
end

d.sampledPath = struct('type',"polyline",'vertices',plan.arcGeometry,'endPoint',plan.path.endPoint);
r.sampledGeometry_mm = 1000*pe.pathDistance(d.pActual,d.sampledPath);
r.desiredSeamOffset_mm = 1000*pe.pathDistance(d.pDesired,plan.path);
r.summary.SampledGeometryRMS_mm = sqrt(trapz(plan.t,r.sampledGeometry_mm.^2)/r.summary.Duration_s);
r.summary.SampledGeometryMax_mm = max(r.sampledGeometry_mm);
r.summary.DesiredSeamOffsetMax_mm = max(r.desiredSeamOffset_mm);

[checks,status] = validatePositionBaseline(plan,d,r,jerk);
writetable(checks,fullfile(folder,'validation.csv'));
writetable(r.summary,fullfile(folder,'summary.csv'));
writetable(r.joints,fullfile(folder,'joints.csv'));
save(fullfile(folder,'data.mat'),'plan','d','r','jerk','jerkTime','source','properties','checks');
plotPositionBaseline(folder,kind,plan,d,r,jerkTime,jerk);
if interpolation
    positionInterpolationDiagnostic(folder,plan,robot.model,tcp,d.sampledPath);
end
end

function [qd,qdd] = estimateDerivatives(t,q)
% Repeated MATLAB gradient on actual timestamps, with one-sided boundaries.
qd = zeros(size(q));
qdd = zeros(size(q));
for j = 1:size(q,2)
    qd(:,j) = gradient(q(:,j),t);
    qdd(:,j) = gradient(qd(:,j),t);
end
end

function [checks,status] = validatePositionBaseline(plan,d,r,jerk)
p = plan.profiles;
settings = plan.settings;
% A reused waypoint belongs to both local profiles and to one global knot.
ends = arrayfun(@(seg) seg.time(end),p);
endpointCounts = arrayfun(@(t) nnz(abs(plan.t-t)<=1e-12),ends);
boundaryMatch = all(endpointCounts==1) && all(abs(arrayfun(@(seg) seg.time(1),p(2:end))-ends(1:end-1))<=1e-12);
stopped = all(arrayfun(@(seg) all(seg.speed([1 end])==0) && all(seg.acceleration([1 end])==0),p));
limits = all(arrayfun(@(seg) seg.length*seg.info.vPeak <= settings.Speed+1e-12 && ...
    seg.length*seg.info.aPeak <= settings.Acceleration+1e-12 && ...
    seg.length*seg.info.jPeak <= settings.Jerk+1e-12 && ...
    all(seg.speed>=-1e-12 & seg.speed<=settings.Speed+1e-12) && ...
    all(abs(seg.acceleration)<=settings.Acceleration+1e-12) && ...
    all(abs(seg.jerk)<=settings.Jerk+1e-12),p));
geometryLimit = 1e-9;
if isfield(plan,'arc')
    % Two polygonal sampling stages, each bounded by its largest sagitta.
    radius = plan.arc.radius;
    for points = {plan.rawGeometry,plan.arcGeometry}
        chord = max(vecnorm(diff(points{1}),2,2));
        geometryLimit = geometryLimit + radius-sqrt(max(0,radius^2-(chord/2)^2));
    end
end
onPath = max(pe.pathDistance(plan.pDesired,plan.path))<=geometryLimit && ...
    max(pe.pathDistance(plan.pDesired,d.sampledPath))<=1e-9;
if isfield(plan,'waypoints')
    [found,indices] = ismembertol([plan.t(1) ends],plan.t,1e-12,'DataScale',1);
    onPath = onPath && all(found) && max(vecnorm(plan.pDesired(indices,:)-plan.waypoints,2,2))<=1e-9;
end
names = ["IK analytical acceptance";"Finite samples";"Strict timestamps";"Unique waypoint timestamps"; ...
    "Stopped segment endpoints";"Tangential limits";"Intended geometry";"Continuous joint increments"; ...
    "Within provisional joint limits";"FK position tolerance";"FK orientation tolerance";"Initial joint branch"];
analytical = cellfun(@(info) string(info.method)=="analytical_closed_form",plan.ikInfo);
passed = [all(plan.ikAccepted & analytical & plan.ikIterations==0); ...
    all(isfinite([plan.pDesired d.pActual plan.q d.qdActual d.qddActual d.vActual plan.vDesired]),'all') && ...
    all(isfinite([d.RActual(:);d.RDesired(:);jerk(:);plan.t])); ...
    all(plan.intervals>0); boundaryMatch; stopped; limits; onPath; ...
    r.summary.MaxJointIncrement_rad<=settings.MaxConsecutiveJointIncrement_rad; ...
    r.summary.MinProvisionalLimitMargin_rad>=0; r.summary.TrackingMax_mm<=0.01; ...
    deg2rad(r.summary.OrientationMax_deg)<=1e-4; max(abs(plan.q(1,:)-plan.startJoints))<=1e-4];
checks = table(names,passed,'VariableNames',{'Check','Passed'});
status = "PASS";
if ~all(passed), status = "VALIDATION_FAILED"; end
end
