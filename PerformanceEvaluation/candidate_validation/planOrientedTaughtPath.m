function plan = planOrientedTaughtPath(kind,settings,request,robot,solveSample)
%PLANORIENTEDTAUGHTPATH Assemble exact geometry, timed poses and analytical IK.
points = request.points_m;
for k = 1:size(points,1)
    pose = [request.rotations_base_tcp(:,:,k),points(k,:).';0 0 0 1];
    solutions = robot.solveIK(pose,struct('qSeed',request.startJoints_rad(:).'));
    assert(solutions.valid,'TrajectoryOptimized:UnreachablePose', ...
        'Recorded pose %d has no validated analytical IK branch. %s',k,solutions.info.message);
end
plan.waypoints = points;
plan.path = struct('type',string(kind),'startPoint',points(1,:),'endPoint',points(end,:));
arc = [];
switch kind
    case "arc"
        [~,arc] = generateCircleWaypoints(points(1,:),points(2,:),points(3,:),2);
    case "circle"
        [~,arc] = generateFullCircleWaypoints(points(1,:),points(2,:),points(3,:),request.direction,3);
        plan.path.endPoint = points(1,:);
    case "multi"
        plan.path.type = "polyline";
        plan.path.vertices = points;
end
if isempty(arc)
    lengths = vecnorm(diff(points,1,1),2,2);
else
    lengths = arc.radius*abs(arc.thetaTotal);
    plan.arc = arc;
    plan.path.center = arc.center(:).';
    plan.path.normal = arc.axis(:).';
    plan.path.sweep_rad = arc.thetaTotal;
end
plan.taughtOrientation = prepareTaughtOrientation(request.rotations_base_tcp,arc,points,kind=="circle");
plan.poseDesired = eye(4);
plan.poseDesired(1:3,1:3) = request.rotations_base_tcp(:,:,1);
plan.t = [];
elapsed = 0;
for k = 1:numel(lengths)
    length = lengths(k);
    [t,s,sd,sdd,sddd,info] = sCurveTimeScaling(settings.Speed/length, ...
        settings.Acceleration/length,settings.Jerk/length,settings.PlanningPeriod);
    t = elapsed+t(:);
    plan.profiles(k) = struct('time',t,'length',length,'info',info, ...
        'progress',s(:),'speed',length*sd(:),'acceleration',length*sdd(:),'jerk',length*sddd(:));
    if k==1
        plan.t = t;
    else
        plan.t = [plan.t;t(2:end)]; %#ok<AGROW>
    end
    elapsed = t(end);
end
[p,R,v,speed,~,progress,segment] = continuousCartesianReference(plan,plan.t);
plan.poseDesired = repmat(eye(4),1,1,numel(plan.t));
plan.poseDesired(1:3,1:3,:) = R;
plan.poseDesired(1:3,4,:) = reshape(p.',3,1,[]);
plan.pDesired = p;
plan.vDesired = v;
plan.tcpSpeed = speed;
plan.segmentIndex = segment;
plan.intervals = diff(plan.t);
segmentStarts = [0;cumsum(lengths(:))];
plan.arcPosition = segmentStarts(segment)+reshape(lengths(segment),[],1).*progress;
plan.startJoints = request.startJoints_rad(:).';
plan.settings = settings;
plan.q = zeros(numel(plan.t),numel(plan.startJoints));
plan.ikInfo = cell(size(plan.t));
plan.ikSeconds = zeros(size(plan.t));
plan.ikIterations = zeros(size(plan.t));
plan.ikAccepted = false(size(plan.t));
plan.request = request;
seed = plan.startJoints;
timer = tic;
for k = 1:numel(plan.t)
    knotTimer = tic;
    [q,info] = solveSample(plan.poseDesired(:,:,k),seed);
    plan.ikSeconds(k) = toc(knotTimer);
    assert(info.success,'TrajectoryOptimized:IKRejected', ...
        'Analytical IK rejected knot %d at %.6f s. %s',k,plan.t(k),info.message);
    seed = q.';
    plan.q(k,:) = seed;
    plan.ikInfo{k} = info;
    plan.ikIterations(k) = info.iterations;
    plan.ikAccepted(k) = info.success;
end
plan.planningSeconds = toc(timer);
end
