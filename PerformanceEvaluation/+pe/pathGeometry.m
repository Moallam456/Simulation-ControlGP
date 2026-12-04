function g = pathGeometry(path)
%PATHGEOMETRY Validate and normalize exact finite seam geometry.
kind = string(path.type);
if ismember(kind,["line","polyline","multi"])
    if kind=="line", v = [path.startPoint(:).';path.endPoint(:).']; else, v = path.vertices; end
    d = diff(v,1,1);
    length = vecnorm(d,2,2);
    assert(size(v,2)==3 && size(v,1)>=2 && all(isfinite(v),'all') && all(length>0),'pe:Geometry','Invalid path vertices.');
    g = struct('kind',"polyline",'vertices',v,'lengths',length,'edges',[0;cumsum(length)],'length',sum(length));
elseif ismember(kind,["circle","arc"])
    c = path.center(:).'; u = path.startPoint(:).'-c; r = norm(u); n = path.normal(:).';
    assert(numel(c)==3 && numel(n)==3 && all(isfinite([c u n])) && r>0 && norm(n)>0,'pe:Geometry','Invalid circle.');
    u=u/r; n=n/norm(n);
    assert(abs(dot(u,n))<1e-8,'pe:Geometry','Circle start lies outside its plane.');
    sweep = 2*pi;
    if isfield(path,'sweep_rad'), sweep = path.sweep_rad; end
    assert(isscalar(sweep) && isfinite(sweep) && abs(sweep)>0 && abs(sweep)<=2*pi && ...
        (kind=="arc" || abs(abs(sweep)-2*pi)<=1e-12),'pe:Geometry','Invalid circular sweep.');
    v=cross(n,u);
    finish=c+r*(cos(sweep)*u+sin(sweep)*v);
    assert(norm(finish-path.endPoint(:).')<1e-8,'pe:Geometry','Circular endpoint is inconsistent.');
    g=struct('kind',kind,'center',c,'u',u,'v',v,'normal',n,'radius',r,'sweep',sweep,'length',r*abs(sweep));
else
    error('pe:Geometry','Unsupported seam geometry.');
end
end
