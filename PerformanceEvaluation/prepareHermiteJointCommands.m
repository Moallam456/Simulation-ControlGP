function kernel = prepareHermiteJointCommands(t,q,v,stopIndices)
%PREPAREHERMITEJOINTCOMMANDS Coefficients in normalized interval coordinates.
t = t(:);
n = numel(t);
assert(n>=2 && all(isfinite(t)) && all(diff(t)>0),'Hermite:InvalidTime', ...
    'Planning timestamps must be finite and strictly increasing.');
assert(ismatrix(q) && ~isempty(q) && size(q,1)==n && isequal(size(q),size(v)) && ...
    all(isfinite(q),'all') && all(isfinite(v),'all'),'Hermite:InvalidKnots', ...
    'Position and velocity arrays must be finite N-by-joint matrices.');
assert(all(isfinite(stopIndices)) && all(stopIndices==fix(stopIndices)) && ...
    all(stopIndices>=1 & stopIndices<=n),'Hermite:InvalidStop','Invalid stop index.');
v(stopIndices,:) = 0;
h = diff(t);
delta = diff(q,1,1);
left = h.*v(1:end-1,:);
right = h.*v(2:end,:);
kernel.t = t;
kernel.q = q;
kernel.velocities = v;
kernel.h = h;
kernel.coefficients = cat(3,q(1:end-1,:),left,3*delta-2*left-right,-2*delta+left+right);
end
