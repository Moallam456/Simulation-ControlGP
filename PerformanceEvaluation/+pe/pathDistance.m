function [distance,s,closest,tangent,ambiguous] = pathDistance(p,path)
%PATHDISTANCE Exact finite seam distance and nearest projected arc length.
assert(size(p,2)==3 && all(isfinite(p),'all'),'pe:Points','Invalid positions.');
g = pe.pathGeometry(path);
n = size(p,1);
ambiguous = false(n,1);
if g.kind=="polyline"
    distance = inf(n,1);
    s = zeros(n,1);
    for k=1:numel(g.lengths)
        a=g.vertices(k,:); u=(g.vertices(k+1,:)-a)/g.lengths(k);
        l=max(0,min(g.lengths(k),(p-a)*u.'));
        e=vecnorm(p-(a+l.*u),2,2);
        station=g.edges(k)+l;
        tie=abs(e-distance)<=1e-12 & abs(station-s)>1e-12;
        better=e<distance-1e-12;
        ambiguous(better)=false;
        ambiguous=ambiguous|tie;
        s(better)=station(better);
        distance(better)=e(better);
        distance=min(distance,e);
    end
else
    a=p-g.center; x=a*g.u.'; y=a*g.v.';
    angle=mod(sign(g.sweep)*atan2(y,x),2*pi);
    s=g.radius*angle;
    ambiguous=hypot(x,y)<=1e-12;
    s(ambiguous)=0;
    if g.kind=="arc"
        outside=(s>g.length+1e-12)&~ambiguous;
        ds=vecnorm(p-path.startPoint(:).',2,2);
        de=vecnorm(p-path.endPoint(:).',2,2);
        s(outside & ds<=de)=0;
        s(outside & ds>de)=g.length;
        ambiguous=ambiguous|(outside & abs(ds-de)<=1e-12);
    end
    s=min(s,g.length);
    [point,~]=pe.pathAt(path,s);
    distance=vecnorm(p-point,2,2);
end
if nargout>=3, [closest,tangent]=pe.pathAt(path,s); end
end
