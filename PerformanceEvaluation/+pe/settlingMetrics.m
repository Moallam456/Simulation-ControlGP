function r=settlingMetrics(t,p,options,R,v)
%SETTLINGMETRICS Sampled/segment-interpolated ISO 9283 7.4 and 7.5.
if nargin<4, R=[]; end
if nargin<5, v=[]; end
t=t(:);
r=struct('status',"unavailable",'reason',"Explicit observation policy and successful completion required", ...
    'stabilization_s',NaN,'overshoot_mm',NaN,'endpointError_mm',NaN, ...
    'plannedEndToCompletion_s',NaN,'residualSpeed_mm_s',NaN);
if isfield(options,'status'), r.outcome=string(options.status); else, r.outcome="unknown"; end
if ~isempty(p) && all(isfinite(p(end,:))) && isfield(options,'goal')
    r.lastObservedError_mm=1000*norm(p(end,:)-options.goal);
end
if ~all(isfield(options,{'status','completion_s','plannedEnd_s','searchStart_s','band_m','tail_s','finalWindow_s'})), return; end
if options.status~="complete", return; end
if isfinite(options.completion_s) && isfinite(options.plannedEnd_s) && options.completion_s>=options.plannedEnd_s
    r.plannedEndToCompletion_s=options.completion_s-options.plannedEnd_s;
end
if ~isempty(v) && isfinite(options.completion_s) && options.completion_s>=t(1) && options.completion_s<=t(end)
    r.residualSpeed_mm_s=1000*norm(interp1(t,v,options.completion_s));
end
r.reason="Incomplete, invalid, or insufficiently stable observation tail";
if any(~isfinite([options.completion_s options.plannedEnd_s options.searchStart_s options.band_m options.tail_s options.finalWindow_s])) || ...
        options.band_m<=0 || options.tail_s<=0 || options.finalWindow_s<=0 || ...
        options.searchStart_s<t(1) || options.searchStart_s>=options.completion_s || ...
        options.plannedEnd_s>options.completion_s || t(end)-options.completion_s+1e-10<options.tail_s || ...
        t(end)-options.finalWindow_s<options.completion_s
    return
end
window=t(end)-options.finalWindow_s;
tail=t>=window;
active=t>=options.searchStart_s;
k=find(active,1);
if k>1 && t(k)>options.searchStart_s, active(k-1)=true; end
if nnz(tail)<2 || any(~isfinite(p(active,:)),'all'), return; end
tWindow=[window;t(t>window)];
center=trapz(tWindow,interp1(t(active),p(active,:),tWindow),1)/options.finalWindow_s;
if any(vecnorm(p(tail,:)-center,2,2)>options.band_m), return; end
ts=[options.searchStart_s;t(t>options.searchStart_s)];
points=interp1(t(active),p(active,:),ts)-center;
times=ts;
for i=1:numel(ts)-1
    a=points(i,:); d=points(i+1,:)-a;
    aa=dot(d,d); bb=2*dot(a,d); cc=dot(a,a)-options.band_m^2;
    discriminant=bb^2-4*aa*cc;
    if aa==0 || discriminant<=0, continue; end
    u=(-bb+[-1 1]*sqrt(discriminant))/(2*aa);
    u=u(u>0&u<1);
    times=[times;ts(i)+u(:)*(ts(i+1)-ts(i))]; %#ok<AGROW>
end
times=unique(times);
mid=(times(1:end-1)+times(2:end))/2;
in=vecnorm(interp1(ts,points,mid),2,2)<=options.band_m;
first=find(in,1);
if isempty(first) || ~in(end), return; end
outside=find(~in & (1:numel(in)).'>first,1,'last');
last=first;
if ~isempty(outside), last=outside+1; end
r.firstEntry_s=times(first); r.sustainedEntry_s=times(last);
r.stabilization_s=times(last)-times(first);
r.overshoot_mm=0;
if ~isempty(outside)
    after=vecnorm(points(ts>=times(first),:),2,2);
    r.overshoot_mm=1000*max(after);
end
r.attainedPosition_m=center;
if isfield(options,'goal'), r.endpointError_mm=1000*norm(center-options.goal); end
if ~isempty(R) && all(isfinite(R(:,:,tail)),'all')
    % SO(3) projection of the mean of the observed final-window rotations.
    [u,~,v]=svd(mean(R(:,:,tail),3));
    r.attainedRotation=u*diag([1 1 det(u*v.')])*v.';
end
r.status="available"; r.reason="";
end
