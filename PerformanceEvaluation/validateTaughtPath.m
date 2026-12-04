function request = validateTaughtPath(kind,request,robot,tcpFK)
%VALIDATETAUGHTPATH Validate the optional taught-input contract before planning.
assert(isstruct(request) && isscalar(request) && all(isfield(request,{'startJoints_rad','points_m'})), ...
    'TrajectoryInput:InvalidRequest','Taught paths require a joint seed and base-frame points.');
assert(all(ismember(fieldnames(request),{'startJoints_rad','points_m','direction', ...
    'rotations_base_tcp','orientationPolicy'})), ...
    'TrajectoryInput:UnsupportedField','The taught request has an unsupported field.');
q = request.startJoints_rad;
limits = robot.params.joints.positionLimits;
assert(isnumeric(q) && isreal(q) && isvector(q) && numel(q)==size(limits,1) && ...
    all(isfinite(q),'all') && all(q(:)>=limits(:,1) & q(:)<=limits(:,2)), ...
    'TrajectoryInput:InvalidSeed','Initial joints must be finite and within provisional limits.');
p = request.points_m;
assert(isnumeric(p) && isreal(p) && ismatrix(p) && size(p,2)==3 && all(isfinite(p),'all'), ...
    'TrajectoryInput:InvalidPoints','Taught points must be a finite N-by-3 array in metres.');
switch kind
    case "line"
        valid = size(p,1)==2;
    case {"arc","circle"}
        valid = size(p,1)==3;
    case "multi"
        valid = size(p,1)>=3;
    otherwise
        error('TrajectoryInput:UnknownType','Unsupported trajectory type %s.',kind);
end
assert(valid,'TrajectoryInput:PointCount','Taught point count is invalid for %s.',kind);
assert(all(vecnorm(diff(p),2,2)>0),'TrajectoryInput:DuplicateWaypoint','Consecutive taught points must differ.');
if kind=="arc" || kind=="circle"
    % Same collinearity threshold as the existing circle geometry generators.
    assert(norm(cross(p(2,:)-p(1,:),p(3,:)-p(1,:)))>=1e-12, ...
        'TrajectoryInput:DegenerateCircle','The taught points are collinear or coincide.');
end
if isfield(request,'direction')
    assert(kind=="circle" && isnumeric(request.direction) && isreal(request.direction) && ...
        isscalar(request.direction) && ismember(request.direction,[-1 1]), ...
        'TrajectoryInput:Direction','Only a full circle accepts direction +1 or -1.');
else
    request.direction = 1;
end
T0 = tcpFK(q);
assert(norm(T0(1:3,4)-p(1,:).')<=1e-9,'TrajectoryInput:StartMismatch', ...
    'The first taught point must agree with the seed TCP within 1e-9 m.');
if isfield(request,'rotations_base_tcp') || isfield(request,'orientationPolicy')
    assert(isfield(request,'rotations_base_tcp') && isfield(request,'orientationPolicy') && ...
        isequal(string(request.orientationPolicy),"enforce_recorded_waypoints"), ...
        'TrajectoryInput:OrientationPolicy','Recorded rotations require the enforce_recorded_waypoints policy.');
    R = request.rotations_base_tcp;
    assert(isnumeric(R) && isreal(R) && isequal(size(R),[3 3 size(p,1)]) && all(isfinite(R),'all'), ...
        'TrajectoryInput:InvalidRotation','Supply one finite rotation per taught point.');
    for k = 1:size(R,3)
        r = R(:,:,k);
        assert(norm(r.'*r-eye(3),'fro')<=1e-8 && abs(det(r)-1)<=1e-8, ...
            'TrajectoryInput:InvalidRotation','Taught rotation %d is not in SO(3).',k);
    end
    assert(norm(T0(1:3,1:3)-R(:,:,1),'fro')<=1e-8,'TrajectoryInput:StartMismatch', ...
        'The first taught rotation must agree with the seed TCP.');
end
end
