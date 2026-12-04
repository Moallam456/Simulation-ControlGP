function result = pathRepeatability(path,stations,runs,commandedR)
%PATHREPEATABILITY ISO 9283 8.2/8.3 normal-plane positioning and components.
if nargin<4, commandedR=[]; end
[p,tangent]=pe.pathAt(path,stations);
assert(numel(stations)>=1 && all(diff(stations)>0),'pe:Stations','Normal-plane stations must be ordered.');
g=pe.pathGeometry(path);
if g.kind=="polyline" && numel(g.lengths)>1
    assert(~any(ismembertol(stations(:),g.edges(2:end-1),1e-12,'DataScale',1)), ...
        'pe:Stations','A sharp vertex needs separately specified incoming or outgoing tests.');
end
n=size(p,1); m=numel(runs);
result=struct('status',"unavailable",'reason',"At least two repetitions are required",'ATp_mm',NaN,'RTp_mm',NaN);
if m<2, return; end
positions=nan(n,3,m); rotations=nan(3,3,n,m);
order=nan(n,m); state=repmat("missing",n,m);
for j=1:m
    x=runs(j).p;
    assert(size(x,2)==3 && size(x,1)>=2,'pe:PathRun','Expected an attained polyline.');
    for k=1:n
        center=[];
        if g.kind~="polyline", center=g.center; end
        [hit,index,u,kind]=intersectPlane(x,p(k,:),tangent(k,:),center);
        state(k,j)=kind;
        if kind~="unique", continue; end
        order(k,j)=index+u;
        positions(k,:,j)=hit;
        if ~isempty(commandedR) && isfield(runs,'R') && ~isempty(runs(j).R)
            r=runs(j).R;
            if u==0, rotations(:,:,k,j)=r(:,:,index);
            elseif u==1, rotations(:,:,k,j)=r(:,:,index+1);
            else
                try
                    rotations(:,:,k,j)=pe.interpolateRotation(r(:,:,index),r(:,:,index+1),u);
                catch ex
                    if ~strcmp(ex.identifier,'pe:AmbiguousRotation'), rethrow(ex); end
                end
            end
        end
    end
end
result.intersections=state;
if any(state~="unique",'all') || any(diff(order,1,1)<=0,'all')
    result.reason="Missing, ambiguous or out-of-order normal-plane intersections";
    return
end
center=mean(positions,3);
radial=reshape(vecnorm(positions-center,2,2),n,m);
result.stationAccuracy_mm=1000*vecnorm(center-p,2,2);
result.stationRepeatability_mm=1000*(mean(radial,2)+3*std(radial,0,2));
result.ATp_mm=max(result.stationAccuracy_mm); result.RTp_mm=max(result.stationRepeatability_mm);
result.status="available"; result.reason=""; result.stations_m=stations(:); result.attained=positions;
result.angularStatus="unavailable"; result.angularReason="Complete commanded and attained rotations required";
if ~isempty(commandedR) && all(isfinite(rotations),'all')
    ap=nan(n,3); rp=ap; overall=nan(n,m);
    for k=1:n
        angular=pe.angularSummary(commandedR(:,:,k),reshape(rotations(:,:,k,:),3,3,m));
        overall(k,:)=angular.SO3_deg(:).';
        if angular.componentStatus=="available"
            ap(k,:)=angular.mean_deg; rp(k,:)=angular.threeSampleStd_deg;
        end
    end
    result.SO3Max_deg=max(overall,[],'all');
    if all(isfinite(ap),'all')
        result.AngularAT_deg=max(abs(ap),[],1);
        result.AngularRT_deg=max(rp,[],1);
        result.stationAngularBias_deg=ap;
        result.angularStatus="available"; result.angularReason="";
    else
        result.angularReason="Euler singularity or ambiguous circular mean";
    end
end
end

function [hit,index,u,status]=intersectPlane(x,p,n,center)
hit=[]; index=NaN; u=NaN; status="missing";
d=(x-p)*n.';
valid=isfinite(d);
side=true(size(d));
if ~isempty(center)
    % The opposite semicircle shares the same mathematical normal plane.
    % Restrict intersection tests to its local radial half-plane.
    side=(x-center)*(p-center).'>0;
end
on=valid & abs(d)<=1e-10;
if any(on(1:end-1)&on(2:end)&(side(1:end-1)|side(2:end))), status="ambiguous"; return; end
segments=find(valid(1:end-1)&valid(2:end)&~on(1:end-1)&~on(2:end)&(sign(d(1:end-1))~=sign(d(2:end))));
uCandidate=-d(segments)./(d(segments+1)-d(segments));
if ~isempty(center)
    candidate=x(segments,:)+uCandidate.*(x(segments+1,:)-x(segments,:));
    keep=(candidate-center)*(p-center).'>0;
    segments=segments(keep); uCandidate=uCandidate(keep);
end
points=find(on&side);
if numel(segments)+numel(points)>1, status="ambiguous"; return; end
if ~isempty(segments)
    index=segments; u=uCandidate;
    if d(index+1)<=d(index), status="wrong_direction"; return; end
elseif ~isempty(points)
    index=min(points,size(x,1)-1); u=double(points>index);
    before=max(1,points-1); after=min(size(x,1),points+1);
    if any(~valid([before after])) || d(before)>1e-10 || d(after)<-1e-10 || ...
            d(after)-d(before)<=1e-10
        status="wrong_direction"; return
    end
else
    return
end
hit=x(index,:)+u*(x(index+1,:)-x(index,:)); status="unique";
end
