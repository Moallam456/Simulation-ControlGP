function [score,pairs] = verifyThresholdRecovery(fixture,plan,robot,intervals,baselineStatus,dense,folder)
%VERIFYTHRESHOLDRECOVERY Independently check a recovered plan and its playback.
id = fixture.id;
intervalStep = max(abs(diff(plan.q,1,1)),[],2);
n = height(intervals);

metrics = workspaceCaseRow(fixture);
metrics = evaluateWorkspaceCandidate(metrics,plan,robot,folder);
command = load(fullfile(folder,'command-data.mat'),'t','q','sampleTimes');
selected = ismembertol(command.t,command.sampleTimes,1e-10,'DataScale',1);
for i = 1:n
    selected = selected | (command.t>=intervals.Start_s(i)-1e-12 & command.t<=intervals.End_s(i)+1e-12);
end
knots = analyzeCollisions(robot,plan.q);
ticks = analyzeCollisions(robot,command.q(selected,:));
pairs = [collisionPairs(id,"PlanningKnot",knots);collisionPairs(id,"CommandTick",ticks)];
checkedCommandTimes = command.t(selected);
save(fullfile(folder,'threshold-collision-detail.mat'),'knots','ticks','checkedCommandTimes');
payloadPerKnot = metrics.Float32Knots_B/numel(plan.t);
fixedPayload = metrics.Float32ActivePayload_B-metrics.Float32Knots_B;
dense10B = payloadPerKnot*dense.Knots(dense.Period_ms==10)+fixedPayload;
dense5B = payloadPerKnot*dense.Knots(dense.Period_ms==5)+fixedPayload;
score = table(id,baselineStatus,metrics.Status,numel(plan.t),n,nnz(~intervals.SameBranch), ...
    max(intervalStep),metrics.SeamRMS_mm,metrics.SeamMax_mm,metrics.TrueTimeRMS_mm,metrics.TrueTimeMax_mm, ...
    metrics.OrientationMax_deg,metrics.PeakJointVelocity_rad_s,metrics.PeakJointAcceleration_rad_s2, ...
    metrics.PeakEstimatedJerk_rad_s3,metrics.ContinuousLimitMargin_rad,metrics.Float32ActivePayload_B, ...
    dense10B,dense5B,knots.summary.sampleCount,knots.summary.collisionCount,ticks.summary.sampleCount, ...
    ticks.summary.collisionCount,'VariableNames',{'Case','ThresholdBaselineStatus','ThresholdPlaybackStatus', ...
    'ThresholdKnots','ThresholdLargeIntervals','ThresholdUnverifiedIntervals','ThresholdMaxCoarseStep_rad', ...
    'ThresholdSeamRMS_mm','ThresholdSeamMax_mm','ThresholdTrueTimeRMS_mm','ThresholdTrueTimeMax_mm', ...
    'ThresholdOrientationMax_deg','ThresholdPeakVelocity_rad_s','ThresholdPeakAcceleration_rad_s2', ...
    'ThresholdPeakEstimatedJerk_rad_s3','ThresholdContinuousLimitMargin_rad','ThresholdActivePayload_B', ...
    'Dense10msEstimatedPayload_B','Dense5msEstimatedPayload_B','ThresholdCheckedKnots', ...
    'ThresholdCollidingKnots','ThresholdCheckedTicks','ThresholdCollidingTicks'});
end

function rows = collisionPairs(id,grid,report)
[i,j,count] = find(report.collisionPairCounts);
rows = table(repmat(id,numel(count),1),repmat(grid,numel(count),1),reshape(report.bodyNames(i),[],1), ...
    reshape(report.bodyNames(j),[],1),count,'VariableNames',{'Case','Grid','BodyA','BodyB','CollidingSamples'});
end
