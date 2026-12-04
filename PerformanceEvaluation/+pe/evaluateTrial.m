function r=evaluateTrial(d,options)
%EVALUATETRIAL Evaluate one aligned trial and explicitly mark missing groups.
arguments
    d (1,1) struct
    options (1,1) struct = struct()
end
t=d.t(:); n=numel(t);
assert(n>=2 && all(isfinite(t)) && all(diff(t)>0),'pe:TrialTime','Invalid analysis grid.');
mask=d.execution.executing(:);
assert(numel(mask)==n,'pe:ExecutionMask','Execution mask size does not match the grid.');
r=struct('trial',d.trial,'execution',d.execution,'t',t);
r.path=unavailable("Actual and independently timed Cartesian reference required");
r.rotation=r.path; r.velocity=r.path;
r.cruise=unavailable("Explicit speed, tolerance and aligned velocities required");
r.pose=unavailable("No valid settled observation policy");
r.corner=unavailable("No explicit corner and local time window");
r.welding=unavailable("No explicit welding geometry and observed or planned welding mask");
r.pathRun=struct('p',nan(n,3),'R',[]);
if isfield(d,'pActual')
    valid=mask&all(isfinite(d.pActual),2);
    r.pathRun.p(valid,:)=d.pActual(valid,:);
    if isfield(d,'RActual')
        r.pathRun.R=d.RActual; r.pathRun.R(:,:,~valid)=NaN;
    end
    if isfield(d,'path') && nnz(valid)>=2
        [distance,s,~,ta,ambiguous]=pe.pathDistance(d.pActual(valid,:),d.path);
        signedProgress=nan(n,1); signedProgress(valid)=s;
        g=pe.pathGeometry(d.path);
        values=nan(n,1); values(valid)=1000*distance;
        geometric=pe.trackingStats(t,values,valid);
        r.path=geometric;
        r.path.seam_mm=values; r.path.progress_m=signedProgress;
        r.path.progressStatus="unavailable"; r.path.progressReason="Ambiguous seam projection, gap, or circular increment";
        indices=find(valid);
        if ~any(ambiguous) && all(diff(indices)==1)
            diffStation=diff(s);
            if g.kind=="circle"
                diffStation=mod(diffStation+g.length/2,g.length)-g.length/2;
            end
            if g.kind~="circle" || all(abs(diffStation)<g.length/2-1e-12)
                unwrapped=[s(1);s(1)+cumsum(diffStation)];
                r.path.progress_m(valid)=unwrapped;
                r.path.coverage_pct=100*min(1,(max(unwrapped)-min(unwrapped))/g.length);
                r.path.backwardTravel_mm=-1000*sum(min(0,diffStation));
                r.path.isOrdered=all(diffStation>=-1e-12);
                r.path.progressStatus="available"; r.path.progressReason="";
            end
        end
        if isfield(d,'pDesired')
            e=d.pActual-d.pDesired;
            r.path.trackingXYZ=pe.trackingStats(t,1000*e,mask);
            r.path.trackingNorm=pe.trackingStats(t,1000*vecnorm(e,2,2),mask);
        end
        if isfield(d,'vActual')
            directed=nan(n,1);
            projected=sum(d.vActual(valid,:).*ta,2);
            projected(ambiguous)=NaN;
            directed(valid)=1000*projected;
            r.path.seamVelocity_mm_s=directed;
            r.path.seamVelocity=pe.trackingStats(t,directed,mask);
        end
    end
    if isfield(options,'settling')
        config=options.settling;
        required={'completion_s','plannedEnd_s','status'};
        for j=1:numel(required)
            k=required{j};
            if isfield(d.execution,k), config.(k)=d.execution.(k); end
        end
        r.pose=pe.settlingMetrics(t,d.pActual,config,optional(d,'RActual'),optional(d,'vActual'));
    end
    if isfield(options,'corner')
        r.corner=pe.cornerMetrics(t,d.pActual,optional(d,'vActual'),options.corner);
    end
    if isfield(options,'welding') && all(isfield(d,{'pDesired','path'}))
        weld=options.welding;
        if isfield(weld,'windowKind') && string(weld.windowKind)=="measured" && isfield(d.execution,'welding')
            r.welding=pe.weldingMetrics(t,d.pActual,optional(d,'RActual'),d.pDesired,d.path,weld,mask&d.execution.welding(:));
        elseif isfield(weld,'windowKind') && string(weld.windowKind)=="planned" && isfield(d.execution,'plannedWelding')
            r.welding=pe.weldingMetrics(t,d.pActual,optional(d,'RActual'),d.pDesired,d.path,weld,mask&d.execution.plannedWelding(:));
        end
    end
end
if all(isfield(d,{'RActual','RDesired'}))
    valid=mask & all(isfinite(reshape(d.RActual,9,n)),1).' & all(isfinite(reshape(d.RDesired,9,n)),1).';
    scalar=nan(n,1); components=nan(n,3);
    if any(valid)
        scalar(valid)=pe.rotationError(d.RDesired(:,:,valid),d.RActual(:,:,valid),nnz(valid));
        components(valid,:)=rad2deg(pe.angleComponents(d.RDesired(:,:,valid),d.RActual(:,:,valid)));
    end
    r.rotation=pe.trackingStats(t,scalar,valid);
    r.rotation.angle_deg=scalar;
    r.rotation.components=pe.trackingStats(t,components,valid);
    if r.rotation.components.status=="available"
        circular=pe.trackingStats(t,[cosd(components),sind(components)],valid);
        x=circular.mean(1:3); y=circular.mean(4:6);
        bias=atan2d(y,x);
        bias(hypot(x,y)<1e-8)=NaN;
        r.rotation.components.mean=bias;
    end
end
if all(isfield(d,{'vActual','vDesired'}))
    r.velocity=pe.trackingStats(t,1000*(vecnorm(d.vActual,2,2)-vecnorm(d.vDesired,2,2)),mask);
    r.velocity.vector=pe.trackingStats(t,1000*(d.vActual-d.vDesired),mask);
    if all(isfield(options,{'commandSpeed_m_s','cruiseTolerance_m_s'})) && all(isfield(d,{'pActual','path'}))
        attained=d.pActual;
        attained(~mask,:)=NaN;
        r.cruise=pe.cruiseMetrics(t,attained,d.vActual,d.vDesired,d.path, ...
            options.commandSpeed_m_s,options.cruiseTolerance_m_s,mask);
    end
end
r.joints=pe.actuatorMetrics(d,options,mask);
if isfield(d,'plannerValidation'), r.plannerValidation=d.plannerValidation; end
end

function y=optional(d,name)
y=[];
if isfield(d,name), y=d.(name); end
end

function r=unavailable(reason)
r=struct('status',"unavailable",'reason',reason);
end
