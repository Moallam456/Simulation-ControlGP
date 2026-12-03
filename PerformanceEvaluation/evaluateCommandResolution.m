function row = evaluateCommandResolution(folder,row,plan,robot,saved,prepare,evaluate)
%EVALUATECOMMANDRESOLUTION Compare position commands on the same global clock.
period = plan.settings.PositionCommandPeriod;
t = (0:ceil(plan.t(end)/period)).'*period;
query = min(t,plan.t(end));
held = t>plan.t(end);
ends = [plan.t(1),arrayfun(@(p) p.time(end),plan.profiles)];
[found,stops] = ismembertol(ends,plan.t,1e-12,'DataScale',1);
assert(all(found),'A planned stop is missing from the knot grid.');
qKnots = plan.q;
vKnots = saved.d.qdActual;
aKnots = saved.d.qddActual;
tKnots = plan.t;
[kernel,timing] = timeInterpolation(prepare,evaluate,tKnots,qKnots,vKnots,query,stops);
writetable(timing,fullfile(folder,'interpolation-timing.csv'));
[q,vAnalytic,aAnalytic,jAnalytic] = evaluate(kernel,query);
vAnalytic(held,:) = 0;
aAnalytic(held,:) = 0;
jAnalytic(held,:) = 0;
assert(all(isfinite([q vAnalytic aAnalytic jAnalytic]),'all') && ...
    all(abs(diff(t)-period)<=1e-12),'Invalid command data or global clock.');
assert(max(abs(q(end,:)-qKnots(end,:)))<=1e-12,'Final position command changed.');
[isKnot,knotIndex] = ismembertol(t,tKnots,1e-12,'DataScale',1);
row.KnotPositionError_rad = max(abs(q(isKnot,:)-qKnots(knotIndex(isKnot),:)),[],'all');
assert(row.KnotPositionError_rad<=1e-12,'A shared timestamp does not match its IK knot.');
[row.MaxStopSpeed_rad_s,row.VelocityJump_rad_s,row.AccelerationJump_rad_s2] = knotDerivatives(kernel,evaluate,stops);

qd = zeros(size(q)); qdd = qd;
for j = 1:size(q,2)
    qd(:,j) = gradient(q(:,j),t);
    qdd(:,j) = gradient(qd(:,j),t);
end
jerk = diff(qdd)./diff(t);
tcp = char(robot.structure.frames.endEffector);
[pDesired,RDesired,vDesired,cruise] = commandReference(plan,query,held);
d = pe.fromReference(robot.model,t,q,pDesired,plan.path,tcp,qd,vDesired);
d.RDesired = RDesired;
d.weldMask = cruise;
r = pe.evaluate(d);
limits = robot.params.joints.positionLimits;
r.joints = pe.planningMetrics(t,q,qd,qdd,limits);
row.Commands = numel(t);
row.PlanningSeamRMS_mm = saved.r.summary.GeometryRMS_mm;
row.PlanningSeamMax_mm = saved.r.summary.GeometryMax_mm;
a = r.summary;
row.CommandSeamRMS_mm = a.GeometryRMS_mm;
row.CommandSeamMax_mm = a.GeometryMax_mm;
row.CommandTrackingRMS_mm = a.TrackingRMS_mm;
row.CommandTrackingMax_mm = a.TrackingMax_mm;
row.OrientationRMS_deg = a.OrientationRMS_deg;
row.OrientationMax_deg = a.OrientationMax_deg;
row.Endpoint_mm = a.FinalPlannedEndpoint_mm;
row.SpeedRMS_mm_s = a.SpeedRMS_mm_s;
row.SpeedMax_mm_s = a.SpeedMaxError_mm_s;
if ismember('WeldMeanSpeed_mm_s',a.Properties.VariableNames)
    row.CruiseMean_mm_s = a.WeldMeanSpeed_mm_s;
    row.CruiseStd_mm_s = a.WeldSpeedStd_mm_s;
end
row.JointSpeed_rad_s = max(r.joints.PeakSpeed_rad_s);
row.JointAcceleration_rad_s2 = max(r.joints.PeakAcceleration_rad_s2);
row.JointJerk_rad_s3 = max(r.joints.PeakEstimatedJerk_rad_s3);
row.JointIncrement_rad = max(r.joints.MaxSampleIncrement_rad);
row.GridLimitMargin_rad = min(r.joints.MinLimitMargin_rad);
row.AnalyticSpeed_rad_s = max(abs(vAnalytic),[],'all');
row.WithinIntervalAcceleration_rad_s2 = max(abs(aAnalytic),[],'all');
row.WithinIntervalJerk_rad_s3 = max(abs(jAnalytic),[],'all');
row.MaxStopOffsetToClock_ms = 1000*max(abs(ends-round(ends/period)*period));
row.FinalHold_ms = 1000*(t(end)-plan.t(end));
row.PrepareMedian_ms = 1000*median(timing.Prepare_s);
row.PrepareRange_ms = 1000*range(timing.Prepare_s);
row.BatchMedian_ms = 1000*median(timing.Batch_s);
row.BatchRange_ms = 1000*range(timing.Batch_s);
row.SingleMedian_us = 1e6*median(timing.SingleInterval_s);
row.SingleRange_us = 1e6*range(timing.SingleInterval_s);
[row,continuous] = storageAndBounds(row,kernel,limits,stops,tKnots,qKnots,vKnots,aKnots,t,q);
if row.ContinuousLimitMargin_rad < 0 || row.GridLimitMargin_rad < 0
    row.Status = "LIMIT_VIOLATION";
end
writetable(r.summary,fullfile(folder,'command-summary.csv'));
writetable(r.joints,fullfile(folder,'command-joints.csv'));
stopsTable = table(ends.',stops(:),period*round(ends(:)/period), ...
    'VariableNames',{'StopTime_s','KnotIndex','NearestCommandTick_s'});
writetable(stopsTable,fullfile(folder,'stops.csv'));
save(fullfile(folder,'command-data.mat'),'t','query','held','q','qd','qdd','jerk','vAnalytic','aAnalytic','jAnalytic', ...
    'd','r','timing','stopsTable','continuous','kernel');
end

function [kernel,timing] = timeInterpolation(prepare,evaluate,t,q,v,query,stops)
kernel = prepare(t,q,v,stops);
evaluate(kernel,query);
sampleIntervals = round(linspace(1,numel(t)-1,200));
singleQuery = (t(sampleIntervals(:))+t(sampleIntervals(:)+1))/2;
evaluate(kernel,singleQuery(1),sampleIntervals(1));
values = zeros(9,3);
for k = 1:size(values,1)
    clock = tic;
    kernel = prepare(t,q,v,stops);
    values(k,1) = toc(clock);
    clock = tic;
    evaluate(kernel,query);
    values(k,2) = toc(clock);
    clock = tic;
    for j = 1:numel(sampleIntervals)
        evaluate(kernel,singleQuery(j),sampleIntervals(j));
    end
    values(k,3) = toc(clock)/numel(sampleIntervals);
end
timing = array2table(values,'VariableNames',{'Prepare_s','Batch_s','SingleInterval_s'});
end

function [stopSpeed,vJump,aJump] = knotDerivatives(kernel,evaluate,stops)
t = kernel.t;
i = (1:numel(t)-1).';
[~,vStart,aStart] = evaluate(kernel,t(1:end-1),i);
[~,vEnd,aEnd] = evaluate(kernel,t(2:end),i);
vJump = max(abs([vStart(1,:);vStart(2:end,:)-vEnd(1:end-1,:);vEnd(end,:)]),[],'all');
aJump = max(abs([aStart(1,:);aStart(2:end,:)-aEnd(1:end-1,:);aEnd(end,:)]),[],'all');
stopSpeed = max(abs([vStart(stops(stops<numel(t)),:);vEnd(stops(stops>1)-1,:)]),[],'all');
end

function [p,R,v,cruise] = commandReference(plan,query,held)
p = interp1(plan.t,plan.pDesired,query,'linear');
speed = interp1(plan.t,plan.tcpSpeed,query,'linear');
speed(held)=0;
cruise = abs(speed-plan.settings.Speed)<=plan.settings.Speed*1e-9;
R0 = plan.poseDesired(1:3,1:3,1);
R = repmat(R0,1,1,numel(query));
if isfield(plan,'arc')
    s = interp1(plan.t,plan.profiles.progress,query,'linear');
    theta = plan.arc.thetaTotal*s.';
    p = (plan.arc.center(:)+plan.arc.radius*(plan.arc.e1(:)*cos(theta)+plan.arc.e2(:)*sin(theta))).';
    p(query==plan.t(end),:) = plan.pDesired(end,:);
    normal = repmat(plan.path.normal,numel(query),1);
    tangent = sign(plan.arc.thetaTotal)*cross(normal,p-plan.path.center,2);
    v = speed.*tangent./vecnorm(tangent,2,2);
elseif numel(plan.profiles)==1
    s = interp1(plan.t,plan.profiles.progress,query,'linear');
    angle = rotm2axang(R0.'*plan.poseDesired(1:3,1:3,end));
    R = pagemtimes(R0,axang2rotm([repmat(angle(1:3),numel(query),1),s*angle(4)]));
    direction = plan.path.endPoint-plan.path.startPoint;
    v = speed.*direction/norm(direction);
else
    interval = discretize(query,plan.t);
    directions = diff(plan.waypoints);
    directions = directions./vecnorm(directions,2,2);
    % At a stop the planned speed is zero. Just after it use the departing segment.
    segment = plan.segmentIndex(interval+1);
    v = speed.*directions(segment,:);
end
end

function [row,continuous] = storageAndBounds(row,kernel,limits,stops,tKnots,qKnots,vKnots,aKnots,t,q)
n = numel(tKnots);
m = numel(t);
j = size(qKnots,2);
hasCubic = isfield(kernel,'coefficients');
row.StopMetadata_B = 4*numel(stops);
payload = [n*(1+j), n*(1+2*j), n*(1+3*j), (n-1)*(2+4*j), m*j];
names = ["KnotsQ","KnotsQV","KnotsQVA","Coefficients","Commands"];
for k = 1:numel(names)
    row.(names(k)+"_f32_B") = 4*payload(k);
    row.(names(k)+"_f64_B") = 8*payload(k);
end
w = whos('tKnots','qKnots','vKnots','aKnots','t','q');
sizes = struct();
for k = 1:numel(w), sizes.(w(k).name) = w(k).bytes; end
row.MATLABKnotsQ_B = sizes.tKnots+sizes.qKnots;
row.MATLABKnotsQV_B = row.MATLABKnotsQ_B+sizes.vKnots;
row.MATLABKnotsQVA_B = row.MATLABKnotsQV_B+sizes.aKnots;
row.MATLABCommands_B = sizes.q;
row.MATLABGridTimes_B = sizes.t;
continuous = struct('lower',min(qKnots(1:end-1,:),qKnots(2:end,:)), ...
    'upper',max(qKnots(1:end-1,:),qKnots(2:end,:)),'reversalCount',0,'overshoot',0);
if hasCubic
    continuous = hermiteIntervalBounds(kernel);
    row.AnalyticSpeed_rad_s = continuous.peakSpeed;
    row.WithinIntervalAcceleration_rad_s2 = continuous.peakAcceleration;
    row.WithinIntervalJerk_rad_s3 = continuous.peakJerk;
    coefficients = kernel.coefficients;
    intervalStarts = tKnots(1:end-1);
    intervalDurations = kernel.h;
    w = whos('coefficients','intervalStarts','intervalDurations');
    row.MATLABCoefficients_B = sum([w.bytes]);
end
margin = min(continuous.lower-limits(:,1).',limits(:,2).'-continuous.upper);
row.ContinuousLimitMargin_rad = min(margin,[],'all');
row.LimitViolationIntervals = nnz(any(margin<0,2));
row.ReversalIntervals = continuous.reversalCount;
row.Overshoot_rad = continuous.overshoot;
end
