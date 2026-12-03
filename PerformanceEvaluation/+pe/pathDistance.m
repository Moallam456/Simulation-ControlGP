function e=pathDistance(p,g)
% Exact finite line, circle, directed arc, or explicitly supplied polyline.
assert(size(p,2)==3 && all(isfinite(p),'all'),'Invalid points');
switch string(g.type)
    case "line"
        e=segment(p,g.startPoint,g.endPoint);
    case "polyline"
        V=g.vertices; assert(size(V,2)==3 && size(V,1)>=2 && all(isfinite(V),'all'),'Invalid vertices');
        e=inf(size(p,1),1);
        for k=1:size(V,1)-1, e=min(e,segment(p,V(k,:),V(k+1,:))); end
    case {"circle","arc"}
        c=g.center(:)'; u=g.startPoint(:)'-c; R=norm(u); z=g.normal(:)';
        assert(R>0 && norm(z)>0,'Invalid circle'); z=z/norm(z); u=u/R;
        assert(abs(dot(u,z))<1e-8,'Start not in plane'); v=cross(z,u);
        a=p-c; x=a*u'; y=a*v'; h=a*z'; rho=hypot(x,y);
        e=hypot(rho-R,h);
        if string(g.type)=="arc"
            sweep=g.sweep_rad; assert(isfinite(sweep) && abs(sweep)>0 && abs(sweep)<=2*pi,'Invalid sweep');
            ang=mod(sign(sweep)*atan2(y,x),2*pi); outside=ang>abs(sweep)+1e-12;
            finish=c+R*(cos(sweep)*u+sin(sweep)*v);
            assert(norm(finish-g.endPoint)<1e-8,'Arc endpoint inconsistent');
            e(outside)=min(vecnorm(p(outside,:)-g.startPoint,2,2),vecnorm(p(outside,:)-finish,2,2));
        end
    otherwise, error('Unsupported path geometry');
end
end
function e=segment(p,a,b)
a=a(:)'; b=b(:)'; d=b-a; assert(all(isfinite([a b])) && dot(d,d)>0,'Invalid segment');
u=max(0,min(1,((p-a)*d')/dot(d,d))); e=vecnorm(p-(a+u.*d),2,2);
end
