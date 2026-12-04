function [bounds,detail] = hermiteIntervalBounds(kernel)
%HERMITEINTERVALBOUNDS Check position extrema and opposing motion continuously.
C = kernel.coefficients;
a = C(:,:,1); b = C(:,:,2); c = C(:,:,3); d = C(:,:,4);
q0 = kernel.q(1:end-1,:); q1 = kernel.q(2:end,:);
lo = min(q0,q1); hi = max(q0,q1);
A = 3*d; B = 2*c; D = B.^2-4*A.*b;
polarity = ones(size(B)); polarity(B<0) = -1;
w = -.5*(B+polarity.*sqrt(max(0,D)));
r1 = w./A; r2 = b./w;
r1(A==0) = -b(A==0)./B(A==0);
r2(A==0 | w==0) = NaN;
r1(D<0 & A~=0) = NaN;
r2(D<0) = NaN;
lower = lo; upper = hi;
for u = {r1,r2}
    x = u{1};
    inside = isfinite(x) & x>0 & x<1;
    value = a(inside)+x(inside).*(b(inside)+x(inside).*(c(inside)+x(inside).*d(inside)));
    lower(inside) = min(lower(inside),value);
    upper(inside) = max(upper(inside),value);
end
v0 = kernel.velocities(1:end-1,:);
v1 = kernel.velocities(2:end,:);
vMin = min(v0,v1); vMax = max(v0,v1);
vertex = -B./(2*A);
interior = vertex>0 & vertex<1;
vVertex = (b+vertex.*(B+vertex.*A))./kernel.h;
vMin(interior) = min(vMin(interior),vVertex(interior));
vMax(interior) = max(vMax(interior),vVertex(interior));
delta = q1-q0;
epsilon = 1e-10;
reversal = (delta>epsilon & vMin < -epsilon) | (delta<-epsilon & vMax>epsilon) | ...
    (abs(delta)<=epsilon & max(lo-lower,upper-hi)>epsilon);
bounds.lower = lower;
bounds.upper = upper;
bounds.reversalCount = nnz(any(reversal,2));
bounds.overshoot = max(max(lo-lower,upper-hi),[],'all');
bounds.peakSpeed = max(max(abs(vMin),abs(vMax)),[],'all');
% Use the actual polynomial endpoints for per-joint checks on rounded coefficients.
speedAtEnds = max(abs(b),abs(b+B+A))./kernel.h;
bounds.peakJointSpeed = speedAtEnds;
bounds.peakJointSpeed(interior) = max(speedAtEnds(interior),abs(vVertex(interior)));
bounds.peakAcceleration = max(max(abs(2*c),abs(2*c+6*d))./kernel.h.^2,[],'all');
bounds.peakJerk = max(abs(6*d)./kernel.h.^3,[],'all');
if nargout>1
    roots={r1,r2};
    extremeTime=repmat(kernel.t(1:end-1),1,size(q0,2));
    over=zeros(size(q0));
    for i=1:numel(roots)
        x=roots{i};
        valid=isfinite(x) & x>0 & x<1;
        value=a+x.*(b+x.*(c+x.*d));
        excess=max(lo-value,value-hi);
        changed=valid & excess>over;
        phaseTime=kernel.t(1:end-1)+kernel.h.*x;
        over(changed)=excess(changed);
        extremeTime(changed)=phaseTime(changed);
        roots{i}(~valid)=NaN;
    end
    % Select the extremum that is opposite the endpoint secant.
    opposite=zeros(size(delta));
    opposite(delta>epsilon)=max(0,-vMin(delta>epsilon));
    opposite(delta<-epsilon)=max(0,vMax(delta<-epsilon));
    flat=abs(delta)<=epsilon;
    opposite(flat)=max(abs(vMin(flat)),abs(vMax(flat)));
    direction=sign(delta);
    direction(flat & abs(vMin)>abs(vMax))=1;
    direction(flat & abs(vMin)<=abs(vMax))=-1;
    u=zeros(size(delta));
    u(direction.*v1<direction.*v0)=1;
    best=min(direction.*v0,direction.*v1);
    useVertex=interior & direction.*vVertex<best;
    u(useVertex)=vertex(useVertex);
    detail=struct('root1',roots{1},'root2',roots{2},'overshoot',over, ...
        'overshootTime',extremeTime,'oppositeVelocity',opposite, ...
        'oppositeTime',kernel.t(1:end-1)+kernel.h.*u,'reversal',reversal);
end
end
