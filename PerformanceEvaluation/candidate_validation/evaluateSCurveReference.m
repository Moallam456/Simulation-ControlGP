function [s,sd,sdd,sddd] = evaluateSCurveReference(info,t)
%EVALUATESCURVEREFERENCE Evaluate constant-jerk phases at arbitrary local times.
% An archived profile has no boundary states. Recover them by replaying the
% unchanged generator from the archived normalized limits and verify durations.
if ~isfield(info,'phaseStart_s')
    [~,~,~,~,~,regenerated] = sCurveTimeScaling(info.requestedVMax, ...
        info.requestedAMax,info.requestedJMax,info.dt);
    assert(max(abs(info.segmentDurations-regenerated.segmentDurations))<=1e-12, ...
        'Archived S-curve durations differ from the unchanged generator.');
    info = regenerated;
end
shape = size(t);
t = t(:);
assert(all(isfinite(t)),'S-curve query times must be finite.');
active = find(info.segmentDurations>0);
assert(~isempty(active),'Expected a positive-duration S-curve.');
edges = [info.phaseStart_s(active);info.T];
x = max(0,min(info.T,t));
phase = active(discretize(x,edges));
tau = x-info.phaseStart_s(phase);
j = info.phaseJerk(phase);
a = info.phaseAcceleration(phase);
v = info.phaseVelocity(phase);
s = info.phaseProgress(phase)+tau.*(v+tau.*(.5*a+tau.*j/6));
sd = v+tau.*(a+.5*j.*tau);
sdd = a+j.*tau;
outside = t<0 | t>info.T;
ends = t<=0 | t>=info.T;
s(t<=0)=0; s(t>=info.T)=1;
sd(ends)=0; sdd(ends)=0;
j(outside)=0;
s=reshape(s,shape); sd=reshape(sd,shape); sdd=reshape(sdd,shape); sddd=reshape(j,shape);
end
