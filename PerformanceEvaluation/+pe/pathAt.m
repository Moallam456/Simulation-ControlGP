function [point,tangent,length] = pathAt(path,s)
%PATHAT Exact position and unit tangent at arc-length stations in metres.
g = pe.pathGeometry(path);
length = g.length;
s = s(:);
assert(all(isfinite(s) & s>=0 & s<=length),'pe:Station','Station is outside the seam.');
if g.kind=="polyline"
    k = discretize(s,g.edges);
    tangent = (g.vertices(k+1,:)-g.vertices(k,:))./g.lengths(k);
    point = g.vertices(k,:)+(s-g.edges(k)).*tangent;
else
    a = sign(g.sweep)*s/g.radius;
    point = g.center+g.radius*(cos(a).*g.u+sin(a).*g.v);
    tangent = sign(g.sweep)*(-sin(a).*g.u+cos(a).*g.v);
end
end
