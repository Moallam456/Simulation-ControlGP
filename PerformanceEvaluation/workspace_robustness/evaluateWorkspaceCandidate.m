function row=evaluateWorkspaceCandidate(row,plan,robot,folder)
%EVALUATEWORKSPACECANDIDATE Score the Experiment 04 active float32 candidate.
saved=load(fullfile(folder,'data.mat'),'d','r');
row.MaxFKPositionResidual_mm=saved.r.summary.TrackingMax_mm;
row.MaxFKOrientationResidual_deg=saved.r.summary.OrientationMax_deg;
row.PlanMaxJointStep_rad=max(saved.r.joints.MaxSampleIncrement_rad);
period=plan.settings.PositionCommandPeriod;
t=(0:ceil(plan.t(end)/period)).'*period;
bounds=[plan.t(1),arrayfun(@(x) x.time(end),plan.profiles)];
[found,stops]=ismembertol(bounds,plan.t,1e-12,'DataScale',1);
assert(all(found),'An exact planned stop was lost.');
[knots,offlineKernel]=candidateHermiteKnots(plan,saved.d.qdActual,stops,'single');
[q,v,a,j,trace]=evaluateActiveHermite(knots,t);
[stopPositions,stopV]=evaluateActiveHermite(knots,knots.t(stops));
[stopP,~,stopVelocity,~,stopAcceleration]=continuousCartesianReference(plan,bounds);
assert(all(isfinite([q v a j]),'all') && max(abs(diff(t)-period))<=1e-12, ...
    'Active command grid or derivatives are invalid.');
assert(isequal(stopPositions,knots.q(stops,:)) && all(stopV==0,'all') && ...
    max(abs(stopVelocity),[],'all')<=1e-12 && max(abs(stopAcceleration))<=1e-12, ...
    'A planned geometry stop or playback stop changed.');
assert(isequal(q(end,:),knots.q(end,:)) && norm(stopP(end,:)-plan.path.endPoint)<=1e-12, ...
    'Final target or retained endpoint changed.');
assert(sum(trace.transitions)==numel(knots.t)-2,'A playback interval was skipped.');

q=double(q);
qd=zeros(size(q)); qdd=qd;
for joint=1:size(q,2)
    qd(:,joint)=gradient(q(:,joint),t);
    qdd(:,joint)=gradient(qd(:,joint),t);
end
tcp=char(robot.structure.frames.endEffector);
p=continuousCartesianReference(plan,t);
d=pe.fromReference(robot.model,t,q,p,plan.path,tcp,qd);
[r,vectorError]=candidateReferenceMetrics(d,plan);
limits=robot.params.joints.positionLimits;
r.joints=pe.planningMetrics(t,q,qd,qdd,limits);
% Full coefficients are built only for this offline interval-extrema check.
envelope=hermiteIntervalBounds(structfun(@double,offlineKernel,'UniformOutput',false));
margin=min(min(envelope.lower-limits(:,1).',limits(:,2).'-envelope.upper),[],'all');
row.ContinuousLimitMargin_rad=margin;
row.Overshoot_rad=envelope.overshoot;
row.ReversalIntervals=envelope.reversalCount;
row.Commands=numel(t);
row.StopCount=numel(stops);
row.MaxStoredStopVelocity_rad_s=double(max(abs(stopV),[],'all'));
row.MaxStopClockOffset_ms=1000*max(abs(bounds-period*round(bounds/period)));
row.FinalHold_ms=1000*(t(end)-plan.t(end));
row.SegmentsAtCruise=nnz(arrayfun(@(x) abs(x.info.vPeak*x.length-plan.settings.Speed)<=1e-12,plan.profiles));
row.SeamRMS_mm=r.summary.GeometryRMS_mm;
row.SeamMax_mm=r.summary.GeometryMax_mm;
row.TrueTimeRMS_mm=r.summary.TrackingRMS_mm;
row.TrueTimeMax_mm=r.summary.TrackingMax_mm;
row.OrientationRMS_deg=r.summary.OrientationRMS_deg;
row.OrientationMax_deg=r.summary.OrientationMax_deg;
row.SpeedRMS_mm_s=r.summary.SpeedRMS_mm_s;
row.SpeedMaxError_mm_s=r.summary.SpeedMaxError_mm_s;
row.EndpointError_mm=r.summary.FinalPlannedEndpoint_mm;
row.PeakJointVelocity_rad_s=max(r.joints.PeakSpeed_rad_s);
row.PeakJointAcceleration_rad_s2=max(r.joints.PeakAcceleration_rad_s2);
row.PeakEstimatedJerk_rad_s3=max(r.joints.PeakEstimatedJerk_rad_s3);
row.CommandMaxJointStep_rad=max(r.joints.MaxSampleIncrement_rad);
row.Float32Knots_B=4*(1+2*size(q,2))*numel(plan.t);
row.Float32ActiveCoefficients_B=4*4*size(q,2);
row.Float32ActivePayload_B=row.Float32Knots_B+row.Float32ActiveCoefficients_B+8+4+4*numel(stops);

singular=zeros(size(plan.q,1),2);
Lref_m=1;
for k=1:size(plan.q,1)
    J=geometricJacobian(robot.model,plan.q(k,:),tcp);
    s=svd([J(1:3,:);J(4:6,:)/Lref_m]);
    singular(k,:)=[s(end),s(1)/s(end)];
end
row.MinSigmaScaled=min(singular(:,1));
row.MaxConditionScaled=max(singular(:,2));

% Only sample endpoints, middle tick and all planned stop poses. No claim
% about positions between samples, external geometry or tracking.
ticks=unique([1;round(numel(t)/2);numel(t)]);
checked=[q(ticks,:);double(stopPositions)];
[checked,indices]=unique(checked,'rows','stable');
sampleTimes=[t(ticks);bounds(:)];
sampleTimes=sampleTimes(indices);
collision=[];
try
    collision=analyzeCollisions(robot,checked);
    row.CollisionSamples=size(checked,1);
    row.CollidingSamples=collision.summary.collisionCount;
    row.MinSampleClearance_m=min(collision.minimumClearance);
    if row.CollidingSamples>0
        row.CollisionStatus="SAMPLED_SELF_COLLISION";
    else
        row.CollisionStatus="NO_SELF_COLLISION_AT_SAMPLES";
    end
catch failure
    row.CollisionStatus="UNCHECKED_COLLISION_ERROR";
    writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(folder,'collision-error.txt'));
end
writetable(r.summary,fullfile(folder,'command-summary.csv'));
writetable(r.joints,fullfile(folder,'command-joints.csv'));
save(fullfile(folder,'command-data.mat'),'t','q','qd','qdd','v','a','j','d','r','vectorError', ...
    'singular','trace','stops','bounds','stopPositions','collision','sampleTimes','envelope');
if margin<0 || min(r.joints.MinLimitMargin_rad)<0
    row.Status="NUMERICAL_VERIFICATION_FAILURE";
    row.Reason="Command interpolation crossed provisional joint limits.";
else
    row.Status="REFERENCE_GENERATED";
end
end
