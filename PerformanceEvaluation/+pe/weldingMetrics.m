function r=weldingMetrics(t,actual,rotation,desired,path,options,mask)
%WELDINGMETRICS Signed seam deviations, torch tilt and bounded-plane CTWD.
r=struct('status',"unavailable",'reason',"Explicit seam normal and welding-window selection required");
if ~isfield(options,'seamNormal_base') || ~any(mask), return; end
valid=mask(:)&all(isfinite([actual desired]),2);
nrow=numel(t); t=t(:);
offset=nan(nrow,3); angles=nan(nrow,2); distance=nan(nrow,1);
axisReady=isfield(options,'axis_tool') && numel(options.axis_tool)==3 && ...
    all(isfinite(options.axis_tool)) && norm(options.axis_tool)>0 && ~isempty(rotation);
surfaceReady=axisReady && all(isfield(options,{'tipOffset_tool_m','surfaceVertices_base_m'}));
if surfaceReady
    [vertices,basis,origin,planeNormal]=plane(options.surfaceVertices_base_m);
    tip=options.tipOffset_tool_m(:);
    assert(numel(tip)==3 && all(isfinite(tip)),'pe:ToolOffset','Invalid contact-tip offset.');
end
indices=find(valid);
if isempty(indices), r.reason="No valid Cartesian observations in the chosen welding window"; return; end
[~,~,foot,tangent,ambiguous]=pe.pathDistance(actual(indices,:),path);
[~,~,~,idealT]=pe.pathDistance(desired(indices,:),path);
normal=options.seamNormal_base;
if isequal(size(normal),[1 3]), normal=repmat(normal,nrow,1); end
assert(isequal(size(normal),[nrow 3]),'pe:SeamNormal','Expected one base-frame normal or one normal row per sample.');
normal=normal(indices,:);
normal=normal-sum(normal.*tangent,2).*tangent;
normals=vecnorm(normal,2,2);
good=~ambiguous & isfinite(normals) & normals>1e-10;
normal(good,:)=normal(good,:)./normals(good);
lateral=cross(normal,tangent,2);
e=actual(indices,:)-foot;
offset(indices(good),:)=[sum((actual(indices(good),:)-desired(indices(good),:)).*idealT(good,:),2), ...
    sum(e(good,:).*lateral(good,:),2),sum(e(good,:).*normal(good,:),2)];
for i=find(good).'
    k=indices(i);
    if ~axisReady || any(~isfinite(rotation(:,:,k)),'all'), continue; end
    R=rotation(:,:,k);
    axis=R*options.axis_tool(:)/norm(options.axis_tool);
    inward=-normal(i,:)*axis;
    angles(k,:)=[atan2(lateral(i,:)*axis,inward),atan2(tangent(i,:)*axis,inward)];
    if surfaceReady
        head=actual(k,:).'+R*tip;
        denom=planeNormal*axis;
        if abs(denom)<=1e-10, continue; end
        hit=planeNormal*(origin.'-head)/denom;
        uv=(head.'+hit*axis.'-origin)*basis.';
        if hit>=0 && inpolygon(uv(1),uv(2),vertices(:,1),vertices(:,2)), distance(k)=hit; end
    end
end
r.offset_mm=1000*offset; r.deviation=pe.trackingStats(t,r.offset_mm,valid);
r.inclination_deg=rad2deg(angles); r.inclination=pe.trackingStats(t,r.inclination_deg,valid);
r.angleError=struct('status',"unavailable",'reason',"An explicit [work travel] angle target is required");
if isfield(options,'targetWorkTravel_rad')
    goal=options.targetWorkTravel_rad;
    assert(isequal(size(goal),[1 2]) && all(isfinite(goal)),'pe:TorchTarget','Expected finite [work travel] angles.');
    delta=angles-goal;
    r.angleError=pe.trackingStats(t,rad2deg(atan2(sin(delta),cos(delta))),valid);
end
r.CTWD_mm=1000*distance; r.ctwd=pe.trackingStats(t,r.CTWD_mm,valid);
r.windowKind=string(options.windowKind);
r.status=r.deviation.status; r.reason=r.deviation.reason;
end

function [uv,b,origin,normal]=plane(p)
assert(size(p,2)==3 && size(p,1)>=3 && all(isfinite(p),'all'),'pe:Surface','A finite planar workpiece polygon is required.');
origin=p(1,:);
[~,s,V]=svd(p-origin,0);
assert(s(2,2)>1e-10 && s(3,3)<1e-8,'pe:Surface','Workpiece polygon must be nondegenerate and planar.');
normal=V(:,3).'; b=V(:,1:2).';
uv=(p-origin)*b.';
assert(polyarea(uv(:,1),uv(:,2))>1e-12,'pe:Surface','Invalid polygon vertex order or area.');
end
