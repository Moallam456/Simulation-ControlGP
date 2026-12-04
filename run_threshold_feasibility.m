function run_threshold_feasibility(folder,archive)
%RUN_THRESHOLD_FEASIBILITY Extend Experiment 06 with the bounded 50 ms sweep.
arguments
    folder (1,1) string
    archive (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
if archive==""
    archive = fullfile(root,'performance-results','Experiment_05_WorkspaceRobustness','r2025b_workspace_01');
end
oldPath = path;
restorePath = onCleanup(@() path(oldPath));
performance = fullfile(root,'PerformanceEvaluation');
trajectory = fullfile(root,'Control','Trajectory');
addpath(root,trajectory,fullfile(trajectory,'Pipeline'),fullfile(trajectory,'TimeScaling'), ...
    performance,fullfile(performance,'candidate_validation'),fullfile(performance,'workspace_robustness'), ...
    fullfile(performance,'feasibility'),fullfile(root,'Final_Architecture'), ...
    fullfile(root,'Final_Architecture','collision_analysis'),'-begin');
cases = readtable(fullfile(folder,'case-results.csv'),'TextType','string');
dense = readtable(fullfile(folder,'planning-attempts.csv'),'TextType','string');
fixtures = jsondecode(fileread(fullfile(archive,'fixtures.json')));
config = jsondecode(fileread(fullfile(archive,'configuration.json')));
settings = config.settings;
assert(settings.PlanningPeriod==.05 && config.commandPeriod_s==.002,'Expected original 50 ms / 2 ms configuration.');
[robot,~,solveDefault] = loadTrajectoryRobot();
[~,~,solveExplicitDefault] = loadTrajectoryRobot(.10);
limitData = jsondecode(fileread(fullfile(root,'Final_Architecture','motor_models','jointVelocityLimits.json')));
jointNames = reshape(string(limitData.jointOrder),1,[]);
assert(string(robot.id)==string(limitData.robot) && ...
    isequal(jointNames,reshape(string(robot.structure.jointNames),1,[])), ...
    'Catalogue velocity limits do not match the robot or joint order.');
qdMax = reshape(limitData.upperActuatorOutputVelocity_rpm,1,[])*2*pi/60;
results = table();
large = table();
collisions = table();
playback = table();
velocity = table();
capacity = table();
defaultMatches = true(4,1);
for k = 1:4
    id = cases.Case(k);
    assert(cases.LocalReachedOriginalKnot(k)==1,'A sweep requires a successful independent local probe.');
    data = load(fullfile(archive,id,'plan.mat'),'plan');
    original = data.plan;
    bad = cases.OriginalFailedKnot(k);
    assert(find(~original.ikAccepted,1)==bad,'Original failure does not match its archive.');
    pose = original.poseDesired(:,:,bad);
    seed = original.q(bad-1,:);
    [qDefault,defaultInfo] = solveDefault(pose,seed);
    [qExplicit,explicitInfo] = solveExplicitDefault(pose,seed);
    defaultMatches(k) = isempty(qDefault) && isempty(qExplicit) && ...
        ~defaultInfo.success && isequal(defaultInfo,explicitInfo) && ...
        string(defaultInfo.message)==cases.OriginalReason(k);
    originalRow = table(id,.10,"ARCHIVED_REJECTION",numel(original.t),nnz(original.ikAccepted), ...
        bad,original.t(bad),cases.OriginalReason(k),0, ...
        'VariableNames',{'Case','Threshold_rad','Outcome','Knots','AcceptedKnots', ...
        'FirstFailedKnot','FirstFailedTime_s','Reason','LargeAcceptedIntervals'});
    results = [results;originalRow]; %#ok<AGROW>
    baseVelocity = thresholdVelocityMetrics(id,.10,original,qdMax,jointNames);
    velocity = [velocity;baseVelocity]; %#ok<AGROW>
    finer = dense(dense.Case==id,:);
    stopCount = numel(original.profiles)+1;
    knotCounts = [numel(original.t),finer.Knots(finer.Period_ms==10),finer.Knots(finer.Period_ms==5)];
    dof = numel(jointNames);
    estimated = 4*(1+2*dof)*knotCounts+4*4*dof+8+4+4*stopCount;
    capacity = [capacity;table(id,knotCounts,stopCount,estimated, ...
        'VariableNames',{'Case','Knots_50_10_5ms','Stops','EstimatedPayload_50_10_5ms_B'})]; %#ok<AGROW>
    cache.keys = zeros(0,1+2*dof);
    cache.traces = {};
    cache.branches = {};
    cache.endJoints = {};
    fixture = fixtures(strcmp({fixtures.id},id));
    fixture.id = id;
    fixture.kind = string(fixture.kind);
    for threshold = [.15 .20 .25]
        settings.ContinuityThreshold_rad = threshold;
        targetFolder = fullfile(folder,id,compose('50ms_%03dmrad',round(threshold*1000)));
        planFile = fullfile(targetFolder,'plan.mat');
        reused = isfile(planFile);
        if reused
            saved = load(planFile,'plan');
            plan = saved.plan;
        else
            mkdir(targetFolder);
            output = evalc('plan = planPositionBaseline(fixture.kind,settings,fixture.request);');
            writelines(string(output),fullfile(targetFolder,'planning.log'));
        end
        assert(isequal(plan.t,original.t) && isequal(plan.poseDesired,original.poseDesired) && ...
            isequal(plan.profiles,original.profiles) && ...
            plan.settings.MaxConsecutiveJointIncrement_rad==threshold, ...
            'Only the experimental joint-step parameter may change the original 50 ms planning input.');
        failed = find(~plan.ikAccepted,1);
        outcome = "IK_REJECTED";
        time = NaN;
        reason = "";
        if isempty(failed)
            outcome = "COMPLETE_IK";
            failed = NaN;
        else
            time = plan.t(failed);
            reason = string(plan.ikInfo{failed}.message);
        end
        if ~reused || outcome=="COMPLETE_IK"
            prepared = struct('plan',plan,'robot',robot);
            baselineStatus = evaluatePositionBaseline(fixture.kind,settings,targetFolder,false,prepared);
        end
        [intervals,cache] = verifyThresholdIntervals(id,plan,robot,solveDefault,threshold,targetFolder,cache);
        [speed,allSpeeds] = thresholdVelocityMetrics(id,threshold,plan,qdMax,jointNames);
        [~,position] = ismember(intervals.End_s,allSpeeds.End_s);
        intervals = [intervals,allSpeeds(position,3:end)];
        large = [large;intervals]; %#ok<AGROW>
        velocity = [velocity;speed]; %#ok<AGROW>
        writetable(allSpeeds,fullfile(targetFolder,'interval-velocity.csv'));
        results = [results;table(id,threshold,outcome,numel(plan.t),nnz(plan.ikAccepted), ...
            failed,time,reason,height(intervals),'VariableNames',originalRow.Properties.VariableNames)]; %#ok<AGROW>
        fprintf('%s %.2f rad %s\n',id,threshold,outcome);
        writetable(results,fullfile(folder,'threshold-attempts.csv'));
        if outcome=="COMPLETE_IK"
            [score,pairs] = verifyThresholdRecovery(fixture,plan,robot,intervals,baselineStatus,finer,targetFolder);
            playback = [playback;score]; %#ok<AGROW>
            collisions = [collisions;pairs]; %#ok<AGROW>
            writetable(playback,fullfile(folder,'threshold-playback.csv'));
            writetable(collisions,fullfile(folder,'threshold-collision-pairs.csv'));
            break
        end
    end
end
writetable(large,fullfile(folder,'threshold-branch-checks.csv'));
writetable(velocity,fullfile(folder,'threshold-velocity.csv'));
writetable(capacity,fullfile(folder,'threshold-payload-capacity.csv'));
thresholdSummary = strings(height(cases),1);
thresholdSummary(1:4) = "NO_COMPLETE_50MS_IK";
cases.RecoveredThreshold_rad = nan(height(cases),1);
cases.LastTestedThreshold_rad = nan(height(cases),1);
cases.ThresholdFirstRejectedTime_s = nan(height(cases),1);
cases.ThresholdVelocityViolatingJoints = strings(height(cases),1);
cases.ThresholdPeakUtilization_pct = nan(height(cases),1);
for k = 1:4
    trial = results(results.Case==cases.Case(k),:);
    cases.LastTestedThreshold_rad(k) = trial.Threshold_rad(end);
    cases.ThresholdFirstRejectedTime_s(k) = trial.FirstFailedTime_s(end);
    screening = velocity(velocity.Case==cases.Case(k) & ...
        velocity.Threshold_rad==trial.Threshold_rad(end),:);
    cases.ThresholdVelocityViolatingJoints(k) = screening.ViolatingJoints;
    cases.ThresholdPeakUtilization_pct(k) = max(screening.PeakUtilization_pct);
    if trial.Outcome(end)=="COMPLETE_IK"
        thresholdSummary(k) = "COMPLETE_50MS_IK_DIAGNOSTIC";
        cases.RecoveredThreshold_rad(k) = trial.Threshold_rad(end);
    end
end
cases.ThresholdSweepOutcome = thresholdSummary;
if ~isempty(playback)
    cases = outerjoin(cases,playback,'Keys','Case','MergeKeys',true,'Type','left');
    [~,order] = ismember(["arc-05";"arc-06";"circle-03";"multi-05";"circle-05";"line-05"],cases.Case);
    cases = cases(order,:);
end
writetable(cases,fullfile(folder,'amended-case-results.csv'));
assert(all(defaultMatches),'The default no longer reproduces an Experiment 05 rejection.');
checks = verifyThresholdSweep(results,playback,large,collisions,defaultMatches,velocity,qdMax);
writetable(checks,fullfile(folder,'threshold-verification.csv'));
assert(all(checks.Passed),'A focused threshold-sweep check failed.');
end
