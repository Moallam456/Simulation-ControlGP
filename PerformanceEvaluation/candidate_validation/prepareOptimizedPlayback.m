function [plan,knots] = prepareOptimizedPlayback(plan,robot,period)
%PREPAREOPTIMIZEDPLAYBACK Validate the complete taught plan before publication.
assert(period==.002 && plan.settings.PlanningPeriod==.05, ...
    'TrajectoryOptimized:Periods','Optimized playback requires 50 ms planning and 2 ms commands.');
t = plan.t;
q = plan.q;
assert(numel(t)>=2 && all(isfinite(t)) && all(diff(t)>0) && all(isfinite(q),'all') && ...
    all(plan.ikAccepted) && all(plan.ikIterations==0) && ...
    all(cellfun(@(x) string(x.method)=="analytical_closed_form",plan.ikInfo)), ...
    'TrajectoryOptimized:InvalidPlan','Expected a complete, finite analytical IK plan.');
limits = robot.params.joints.positionLimits;
assert(all(abs(diff(q,1,1))<=plan.settings.MaxConsecutiveJointIncrement_rad,'all'), ...
    'TrajectoryOptimized:Continuity','A consecutive IK step exceeds the configured guard.');
assert(all(q>=limits(:,1).' & q<=limits(:,2).','all'), ...
    'TrajectoryOptimized:PositionLimit','A planning knot exceeds provisional position limits.');
assert(max(abs(q(1,:)-plan.startJoints))<=1e-4,'TrajectoryOptimized:SeedMismatch', ...
    'The first IK solution differs from the taught seed.');
edges = [t(1);reshape(arrayfun(@(x) x.time(end),plan.profiles),[],1)];
[found,stops] = ismember(edges,t);
assert(all(found) && stops(1)==1 && stops(end)==numel(t), ...
    'TrajectoryOptimized:StopMismatch','Every exact stop must be retained on the planning grid.');
[~,~,~,speed,acceleration] = continuousCartesianReference(plan,edges);
assert(all(abs(speed)<=1e-12) && all(abs(acceleration)<=1e-12),'TrajectoryOptimized:StopMismatch', ...
    'Cartesian motion must stop at segment boundaries.');

tcp = char(robot.structure.frames.endEffector);
positionResidual = zeros(size(t));
rotationResidual = zeros(size(t));
for k = 1:numel(t)
    pose = getTransform(robot.model,q(k,:),tcp);
    positionResidual(k) = norm(pose(1:3,4)-plan.poseDesired(1:3,4,k));
    rotationResidual(k) = rotationDifference(pose(1:3,1:3),plan.poseDesired(1:3,1:3,k));
end
assert(max(positionResidual)<=1e-5 && max(rotationResidual)<=1e-4, ...
    'TrajectoryOptimized:FKResidual','IK knots exceed existing FK residual tolerances.');

[anchorTimes,recorded] = taughtAnchorTimes(plan,edges);
[~,orientation] = continuousCartesianReference(plan,anchorTimes);
anchorError = rotationDifference(orientation,recorded);
assert(max(anchorError)<=1e-8,'TrajectoryOptimized:OrientationMismatch', ...
    'The continuous orientation law missed a recorded rotation.');

slopes = zeros(size(q));
for j = 1:size(q,2)
    slopes(:,j) = gradient(q(:,j),t);
end
[knots,kernel] = candidateHermiteKnots(plan,slopes,stops,'single');
assert(all(knots.v(stops,:)==0,'all'),'TrajectoryOptimized:StopMismatch','Nonzero stored stop slope.');
bounds = hermiteIntervalBounds(structfun(@double,kernel,'UniformOutput',false));
assert(all(bounds.lower>=limits(:,1).' & bounds.upper<=limits(:,2).','all'), ...
    'TrajectoryOptimized:PositionLimit','A continuous Hermite joint extremum exceeds provisional limits.');
catalogue = jsondecode(fileread(fullfile(robot.paths.root,'motor_models','jointVelocityLimits.json')));
names = reshape(string(catalogue.jointOrder),1,[]);
assert(isequal(names,reshape(string(robot.structure.jointNames),1,[])), ...
    'TrajectoryOptimized:VelocityMetadata','Catalogue joint order differs from the robot.');
qdMax = reshape(catalogue.upperActuatorOutputVelocity_rpm,1,[])*2*pi/60;
peak = max(bounds.peakJointSpeed,[],1);
violating = peak>qdMax;
assert(~any(violating),'TrajectoryOptimized:VelocityLimit', ...
    'Continuous Hermite velocity exceeds catalogue limits at %s.',strjoin(names(violating),', '));

midpoints = (t(1:end-1)+t(2:end))/2;
collisionTimes = unique([t;midpoints;anchorTimes]);
checked = evaluateActiveHermite(knots,collisionTimes);
collision = analyzeCollisions(robot,double(checked));
assert(~any(collision.isSelfColliding),'TrajectoryOptimized:SampledCollision', ...
    'Self-collision was found at %d sampled poses.',nnz(collision.isSelfColliding));

anchorJoints = evaluateActiveHermite(knots,anchorTimes);
playbackOrientationError = zeros(size(anchorTimes));
for k = 1:numel(anchorTimes)
    pose = getTransform(robot.model,double(anchorJoints(k,:)),tcp);
    playbackOrientationError(k) = rotationDifference(pose(1:3,1:3),recorded(:,:,k));
end
assert(max(playbackOrientationError)<=1e-4,'TrajectoryOptimized:PlaybackOrientationMismatch', ...
    'Hermite playback misses a taught orientation at the existing IK angular tolerance.');
% Record the interpolation error separately from exact desired-pose enforcement.
[~,~,knotAcceleration] = evaluateActiveHermite(knots,t);
knotAcceleration(end,:) = 0;
plan.q = double(knots.q);
plan.qd = double(knots.v);
plan.qdd = double(knotAcceleration);
plan.stopIndices = stops;
plan.segmentBoundaries_s = edges;
plan.validationStatus = "NUMERICAL_PASS";
plan.validation = struct('positionResidual_m',positionResidual,'orientationResidual_rad',rotationResidual, ...
    'orientationAnchorTimes_s',anchorTimes,'orientationAnchorResidual_rad',anchorError, ...
    'playbackAnchorOrientationError_rad',playbackOrientationError,'peakJointVelocity_rad_s',peak, ...
    'provisionalVelocityLimit_rad_s',qdMax,'velocityValidationStatus',string(catalogue.validationStatus), ...
    'continuousPositionLimitMargin_rad',min(min(bounds.lower-limits(:,1).',limits(:,2).'-bounds.upper),[],'all'), ...
    'collisionSamples',numel(collisionTimes),'collidingSamples',nnz(collision.isSelfColliding), ...
    'collisionCoverage',"planning knots, interval midpoints, and orientation anchors");
end

function [times,rotations] = taughtAnchorTimes(plan,edges)
model = plan.taughtOrientation;
rotations = model.rotations;
times = edges;
if model.circular
    info = plan.profiles(1).info;
    times = reshape(model.anchors,[],1);
    for k = 2:numel(times)-1
        anchor = times(k);
        times(k) = fzero(@(x) evaluateSCurveReference(info,x)-anchor,[0,info.T]);
    end
    times([1 end]) = edges([1 end]);
end
end

function angle = rotationDifference(a,b)
r = pagemtimes(a,'transpose',b,'none');
skew = [reshape(r(3,2,:)-r(2,3,:),[],1),reshape(r(1,3,:)-r(3,1,:),[],1), ...
    reshape(r(2,1,:)-r(1,2,:),[],1)]/2;
trace = reshape(r(1,1,:)+r(2,2,:)+r(3,3,:),[],1);
angle = atan2(vecnorm(skew,2,2),(trace-1)/2);
end
