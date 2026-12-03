function [positionDelta,timeDelta,orientationDelta] = verifyExactCircularGeometry(data,legacy,label,tol)
%VERIFYEXACTCIRCULARGEOMETRY Check the fixed taught circle fixtures and timing.
if label=="Arc"
    offsets = [0 .20 .40; 0 .14 0; 0 0 0];
    centerOffset = [.20; (.14^2-.20^2)/(2*.14); 0];
else
    offsets = [0 .15 .30; 0 .15 0; 0 0 0];
    centerOffset = [.15; 0; 0];
end

p0 = data.startPose(1:3,4);
taught = p0+offsets;
assert(max(abs(data.taughtPoints-taught),[],'all')<=tol,'Taught points changed.');
center = p0+centerOffset;
radius = norm(centerOffset);
e1 = -centerOffset/radius;
normal = [0;0;-1];
e2 = cross(normal,e1);
angle = @(point) mod(atan2(e2.'*(point-center),e1.'*(point-center)),2*pi);
if label=="Arc"
    sweep = angle(taught(:,3));
    assert(angle(taught(:,2))>tol && angle(taught(:,2))<sweep-tol, ...
        'The selected angular sweep misses the intermediate taught point.');
    finish = taught(:,3);
else
    sweep = 2*pi;
    finish = taught(:,1);
end
assert(abs(data.arc.thetaTotal-sweep)<=tol && norm(data.arc.center-center)<=tol && ...
    abs(data.arc.radius-radius)<=tol && norm(data.arc.axis-normal)<=tol, ...
    'The constructed circle disagrees with the taught fixture.');

assert(norm(data.position(:,1)-taught(:,1))<=tol && norm(data.position(:,end)-finish)<=tol && ...
    norm((data.position(:,end)-p0)-(legacy.pPath(:,end)-legacy.pPath(:,1)))<=tol, ...
    'A circular path endpoint or closure changed.');
radial = data.position-center;
radialError = max(abs(vecnorm(radial,2,1)-radius));
planeError = max(abs(normal.'*radial));
assert(radialError<=tol && planeError<=tol,'A position is off the intended circle or plane.');

L = radius*abs(sweep);
v = .10; a = .25; j = 1; dt = .05;
assert(abs(data.profile.length-L)<=tol && ...
    max(abs([data.profile.info.requestedVMax, data.profile.info.requestedAMax, ...
    data.profile.info.requestedJMax]-[v a j]/L))<=tol, ...
    'The normalized S-curve limits do not use the exact length.');
transition = v/a+a/j;
assert(L>v*transition,'Fixture must reach cruise.');
duration = L/v+transition;
expected = 0:dt:duration;
if abs(expected(end)-duration)<=tol
    expected(end) = duration;
else
    expected(end+1) = duration;
end
assert(isequal(size(data.time),size(expected)) && all(diff(data.time)>0), ...
    'Unexpected sample count or timestamps for exact length.');
timeDelta = max(abs(data.time-expected));
assert(timeDelta<=tol,'Time grid disagrees with exact-length S-curve duration.');

[~,progress] = sCurveTimeScaling(v/L,a/L,j/L,dt);
assert(max(abs(data.profile.progress(:)-progress(:)))<=tol,'Unexpected normalized progress.');
theta = sweep*progress;
expectedPoints = center+radius*(e1*cos(theta)+e2*sin(theta));
positionDelta = max(vecnorm(data.position-expectedPoints,2,1));
assert(positionDelta<=tol,'Positions do not follow the taught sweep at planned progress.');

% Both robot_ver2 fixtures hold the tool orientation at every progress value.
% The older UR5 full-circle fixture used a different orientation sweep.
relative = pagemtimes(data.startPose(1:3,1:3).',data.pose(1:3,1:3,:));
skew = relative-permute(relative,[2 1 3]);
skewNorm = sqrt(skew(3,2,:).^2+skew(1,3,:).^2+skew(2,1,:).^2);
traceMinusOne = relative(1,1,:)+relative(2,2,:)+relative(3,3,:)-1;
orientationDelta = max(abs(atan2(skewNorm,traceMinusOne)),[],'all');
assert(orientationDelta<=tol,'The robot_ver2 orientation changed along normalized progress.');
end
