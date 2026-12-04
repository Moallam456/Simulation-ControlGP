function [trace,branches,lastQ] = inspectRejectedInterval(id,plan,bad,robot,solve,sequentialOnly)
%INSPECTREJECTEDINTERVAL Probe the original failed pose with the unmodified solver.
if nargin<6, sequentialOnly = false; end
seed = plan.q(bad-1,:);
failedPose = plan.poseDesired(:,:,bad);
lastQ = [];
trace = table();
branches = table();
if ~sequentialOnly
    [trace,branches] = probe(id,"OriginalFailedKnot",plan.t(bad),failedPose,seed,robot,solve);
end
if id=="circle-05" && ~sequentialOnly
    % Independent position-neighbor and fixed-position orientation probes.
    dt = plan.t(bad)-plan.t(bad-1);
    times = plan.t(bad)+dt*[-1,-.5,.5,1];
    assert(all(times>=plan.t(1) & times<=plan.t(end)),'Neighbor probes are outside the path.');
    [p,R] = continuousCartesianReference(plan,times);
    for i = 1:numel(times)
        [row,available] = probe(id,"TaughtOrientationNeighbor",times(i), ...
            [R(:,:,i),p(i,:).';0 0 0 1],seed,robot,solve);
        trace = [trace;row]; %#ok<AGROW>
        branches = [branches;available]; %#ok<AGROW>
    end
    for axis = ["X","Y"]
        for degrees = [-30,30]
            target = failedPose;
            if axis=="X"
                rotation = [1 0 0;0 cosd(degrees) -sind(degrees);0 sind(degrees) cosd(degrees)];
            else
                rotation = [cosd(degrees) 0 sind(degrees);0 1 0;-sind(degrees) 0 cosd(degrees)];
            end
            target(1:3,1:3) = rotation*failedPose(1:3,1:3);
            label = compose("FixedPositionRotateBase%s_%+ddeg",axis,degrees);
            [row,available] = probe(id,label,plan.t(bad),target,seed,robot,solve);
            trace = [trace;row]; %#ok<AGROW>
            branches = [branches;available]; %#ok<AGROW>
        end
    end
    return
end

times = linspace(plan.t(bad-1),plan.t(bad),11);
times = times(2:end);
[p,R] = continuousCartesianReference(plan,times);
for i = 1:numel(times)
    target = [R(:,:,i),p(i,:).';0 0 0 1];
    if i==numel(times)
        assert(norm(target-failedPose,'fro')<1e-10,'Continuous pose differs from the archived failed knot.');
        target = failedPose;
    end
    [row,available,q] = probe(id,"Sequential",times(i),target,seed,robot,solve);
    trace = [trace;row]; %#ok<AGROW>
    branches = [branches;available]; %#ok<AGROW>
    if ~row.Accepted, return; end
    seed = q.';
end
lastQ = seed;
end

function [row,candidates,q] = probe(id,label,time,target,seed,robot,solve)
limits = robot.params.joints.positionLimits;
lower = limits(:,1).';
upper = limits(:,2).';
analytical = robot.solveIK(target,struct('qSeed',seed));
[q,online] = solve(target,seed);
% Annotate public IK branches with their nearest legal 2*pi representation.
% Only the existing solver determines acceptance and selects a branch.
canonical = analytical.q;
turn = 2*pi;
nearest = round((seed-canonical)/turn);
nearest = min(max(nearest,ceil((lower-canonical)/turn)),floor((upper-canonical)/turn));
aligned = canonical+turn*nearest;
delta = aligned-seed;
steps = max(abs(delta),[],2);
margins = min(min(aligned-lower,upper-aligned),[],2);
count = size(canonical,1);
selected = false(count,1);
chosenStep = NaN;
if online.success
    selected = all(abs(aligned-q.')<1e-12,2);
    chosenStep = max(abs(q.'-seed));
end
nearestStep = NaN;
if count>0, nearestStep = min(steps); end
seedSigma = scaledSingularValues(robot,seed);
candidateSigma = zeros(count,2);
for i = 1:count
    candidateSigma(i,:) = scaledSingularValues(robot,aligned(i,:));
end

radiusMargin = NaN;
if id=="circle-05"
    % Evaluate the pre-branch guard in robot_ver2's closed form.
    flange = target/robot.params.tool.TFlangeTCP;
    radiusMargin = norm(flange(1:2,4)-0.0555*flange(1:2,3))-0.2425;
end
row = table(id,label,time,logical(online.success),count,string(online.message), ...
    string(analytical.info.message),nearestStep,chosenStep,min(min(seed-lower,upper-seed)), ...
    seedSigma(1),seedSigma(2),radiusMargin,target(1,4),target(2,4),target(3,4), ...
    'VariableNames',{'Case','Probe','Time_s','Accepted','Branches','PlannerReason','AnalyticalReason', ...
    'NearestStep_rad','SelectedStep_rad','SeedLimitMargin_rad','SeedSigmaMin','SeedCondition', ...
    'BaseRadiusMargin_m','TCPx_m','TCPy_m','TCPz_m'});
row.Seed_rad = seed;
row.TargetRotationRowMajor = reshape(target(1:3,1:3).',1,[]);
candidates = table(repmat(id,count,1),repmat(label,count,1),repmat(time,count,1), ...
    (1:count).',canonical,aligned,delta,steps,margins,candidateSigma(:,1),candidateSigma(:,2), ...
    analytical.info.positionErrors,analytical.info.orientationErrors,selected, ...
    'VariableNames',{'Case','Probe','Time_s','Branch','Canonical_rad','Aligned_rad','Delta_rad', ...
    'MaxAbsDelta_rad','LimitMargin_rad','SigmaMin','Condition','PositionResidual_m', ...
    'OrientationResidual_rad','Selected'});
end

function values = scaledSingularValues(robot,q)
J = geometricJacobian(robot.model,q,char(robot.structure.frames.endEffector));
lengthScale_m = 1;
s = svd([J(1:3,:);J(4:6,:)/lengthScale_m]);
values = [s(end),s(1)/s(end)];
end
