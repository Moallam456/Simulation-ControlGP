function s=planningMetrics(t,q,qd,qdd,limits)
% Reference feasibility, independent of actuator calibration. Limits optional.
t=t(:); n=numel(t); assert(n>=2 && all(isfinite(t)) && all(diff(t)>0),'Invalid time');
assert(isequal(size(q),[n 6],size(qd),size(qdd)) && all(isfinite([q qd qdd]),'all'),'Invalid joint arrays');
j=diff(qdd)./diff(t); s=table((1:6)',max(abs(diff(q)),[],1)',max(abs(qd),[],1)',max(abs(qdd),[],1)',max(abs(j),[],1)','VariableNames',{'Joint','MaxSampleIncrement_rad','PeakSpeed_rad_s','PeakAcceleration_rad_s2','PeakEstimatedJerk_rad_s3'});
if nargin>=5 && ~isempty(limits)
    assert(isequal(size(limits),[6 2]) && all(isfinite(limits),'all') && all(limits(:,1)<limits(:,2)),'Invalid limits');
    s.MinLimitMargin_rad=min(min(q-limits(:,1)',limits(:,2)'-q),[],1)';
end
end
