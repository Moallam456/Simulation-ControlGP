function bounds = hermiteIntervalBounds(kernel)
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
bounds.peakAcceleration = max(max(abs(2*c),abs(2*c+6*d))./kernel.h.^2,[],'all');
bounds.peakJerk = max(abs(6*d)./kernel.h.^3,[],'all');
end
