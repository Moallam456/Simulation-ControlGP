function r=interpolateRotation(a,b,u)
%INTERPOLATEROTATION Shortest SO(3) geodesic between validated rotation matrices.
assert(all(u>=0 & u<=1),'pe:RotationFraction','Rotation query must lie in its interpolation interval.');
n=max(size(a,3),size(b,3));
if size(a,3)==1, a=repmat(a,1,1,n); end
if size(b,3)==1, b=repmat(b,1,1,n); end
pe.rotationError(a,b,n);
x=rotm2axang(pagemtimes(a,'transpose',b,'none'));
assert(all(abs(x(:,4)-pi)>1e-8),'pe:AmbiguousRotation','An exact half turn has ambiguous shortest interpolation.');
r=pagemtimes(a,axang2rotm([x(:,1:3),x(:,4).*u(:)]));
end
