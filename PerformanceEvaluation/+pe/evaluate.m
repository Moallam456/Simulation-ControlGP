function r = evaluate(d)
% All input distances m, angles rad, time s. Arrays N-by-channel.
arguments
    d (1,1) struct
end
required = {'t','pDesired','pActual','path','status','source'};
assert(all(isfield(d,required)), 'Missing required data fields');
t=d.t(:); n=numel(t);
assert(n>=2 && all(isfinite(t)) && all(diff(t)>0),'Invalid time');
assert(isequal(size(d.pDesired),[n 3]) && isequal(size(d.pActual),[n 3]),'TCP dimensions');
assert(all(isfinite([d.pDesired d.pActual]),'all'),'Nonfinite TCP');
assert(ismember(string(d.source),["synthetic","reference","preliminary","calibrated","hardware"]),'Invalid source');
assert(ismember(string(d.status),["complete","incomplete","timeout","unknown"]),'Invalid status');
r.source=string(d.source); r.status=string(d.status); r.t=t;
r.pDesired=d.pDesired; r.pActual=d.pActual;
r.tracking_mm=1000*vecnorm(d.pActual-d.pDesired,2,2);
r.geometry_mm=1000*pe.pathDistance(d.pActual,d.path);
r.summary=table(r.source,r.status,t(end)-t(1),wrms(t,r.tracking_mm),max(r.tracking_mm),wrms(t,r.geometry_mm),max(r.geometry_mm),1000*norm(d.pActual(end,:)-d.pDesired(end,:)),1000*norm(d.pActual(end,:)-d.path.endPoint), 'VariableNames',{'Source','Status','Duration_s','TrackingRMS_mm','TrackingMax_mm','GeometryRMS_mm','GeometryMax_mm','FinalActiveTarget_mm','FinalPlannedEndpoint_mm'});
r.joints=table();
if isfield(d,'qActual') && isfield(d,'qDesired')
    a=channel(d.qActual,n,6); b=channel(d.qDesired,n,6); e=rad2deg(a-b);
    r.joints=table((1:6)',wrms(t,e)',max(abs(e),[],1)','VariableNames',{'Joint','PositionRMS_deg','PositionMax_deg'});
    pairs={'qdActual','VelocityPeak_rad_s';'qddActual','AccelerationPeak_rad_s2';'jerkActual','JerkPeak_rad_s3';'torque','TorquePeak_Nm'};
    for k=1:size(pairs,1)
        if isfield(d,pairs{k,1}), x=channel(d.(pairs{k,1}),n,6); r.joints.(pairs{k,2})=max(abs(x),[],1)'; end
    end
    if isfield(d,'qdActual') && isfield(d,'qdDesired')
        e=channel(d.qdActual,n,6)-channel(d.qdDesired,n,6); r.joints.VelocityRMS_rad_s=wrms(t,e)';
    end
    if isfield(d,'torque') && isfield(d,'qdActual')
        power=d.torque.*d.qdActual; r.joints.MechanicalWork_J=trapz(t,power,1)'; r.joints.TorqueRMS_Nm=wrms(t,d.torque)';
    end
end
if isfield(d,'RActual') && isfield(d,'RDesired')
    r.orientation_deg=pe.rotationError(d.RDesired,d.RActual,n);
    r.summary.OrientationRMS_deg=wrms(t,r.orientation_deg); r.summary.OrientationMax_deg=max(r.orientation_deg);
end
if isfield(d,'vActual') && isfield(d,'vDesired')
    r.speedActual=1000*vecnorm(channel(d.vActual,n,3),2,2); r.speedDesired=1000*vecnorm(channel(d.vDesired,n,3),2,2);
    e=r.speedActual-r.speedDesired; r.summary.SpeedRMS_mm_s=wrms(t,e); r.summary.SpeedMaxError_mm_s=max(abs(e));
    if isfield(d,'weldMask')
        m=logical(d.weldMask(:)); assert(numel(m)==n,'Mask dimensions');
        % Integrate only intervals whose two endpoints are in the welding region.
        w=diff(t).*double(m(1:end-1)&m(2:end));
        if sum(w)>0
            avg=@(x) sum(w.*(x(1:end-1)+x(2:end))/2)/sum(w);
            r.summary.WeldMeanSpeed_mm_s=avg(r.speedActual);
            r.summary.WeldSpeedStd_mm_s=sqrt(avg((r.speedActual-avg(r.speedActual)).^2));
            r.summary.WeldSpeedRMS_mm_s=sqrt(avg(e.^2));
        end
    end
end
if isfield(d,'tRef')
    tr=d.tRef(:); assert(numel(tr)==n && all(isfinite(tr)) && all(diff(tr)>=-1e-10),'Invalid reference clock');
    r.tRef=tr; r.summary.ReferenceElapsed_s=tr(end)-tr(1); r.summary.ClockLag_s=(t(end)-t(1))-(tr(end)-tr(1));
end
if isfield(d,'qCommand') && isfield(d,'qDesired')
    cmd=channel(d.qCommand,n,6); ref=channel(d.qDesired,n,6);
    r.summary.CommandDeviationMax_deg=max(abs(rad2deg(cmd-ref)),[],'all');
end
end
function x=channel(x,n,c)
assert(isequal(size(x),[n c]) && all(isfinite(x),'all'),'Invalid channel');
end
function x=wrms(t,e)
stats=pe.trackingStats(t,e);
x=stats.rms;
end
