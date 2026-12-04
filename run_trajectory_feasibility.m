function folder = run_trajectory_feasibility(runID,archive)
%RUN_TRAJECTORY_FEASIBILITY Diagnose only the six flagged Experiment 05 fixtures.
arguments
    runID (1,1) string = ""
    archive (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
oldPath = path;
restorePath = onCleanup(@() path(oldPath));
performance = fullfile(root,'PerformanceEvaluation');
trajectory = fullfile(root,'Control','Trajectory');
addpath(root,trajectory,fullfile(trajectory,'Pipeline'),fullfile(trajectory,'TimeScaling'), ...
    performance,fullfile(performance,'candidate_validation'), ...
    fullfile(performance,'workspace_robustness'),fullfile(performance,'feasibility'), ...
    fullfile(root,'Final_Architecture'),fullfile(root,'Final_Architecture','collision_analysis'),'-begin');
if archive==""
    archive = fullfile(root,'performance-results','Experiment_05_WorkspaceRobustness','r2025b_workspace_01');
end
archiveConfig = jsondecode(fileread(fullfile(archive,'configuration.json')));
fixtures = jsondecode(fileread(fullfile(archive,'fixtures.json')));
original = readtable(fullfile(archive,'case-results.csv'),'TextType','string');
ids = ["arc-05";"arc-06";"circle-03";"multi-05";"circle-05";"line-05"];
[found,index] = ismember(ids,original.Case);
assert(all(found),'The Experiment 05 run does not contain all six flagged cases.');
cases = original(index,{'Case','Status','Reason','FirstFailedSample','CollisionStatus'});
cases.Properties.VariableNames(2:5) = {'OriginalStatus','OriginalReason','OriginalFailedKnot','OriginalCollisionStatus'};
cases.Outcome = strings(height(cases),1);
stringColumns = ["LastAttemptReason","PlaybackStatus"];
for name = stringColumns
    cases.(name) = strings(height(cases),1);
end
numericColumns = ["OriginalFailedTime_s","LocalReachedOriginalKnot","FailedPoseBranches", ...
    "NearestCandidateStep_rad","PrecedingCondition","AdoptedStudyPeriod_ms","LastAttemptPeriod_ms", ...
    "LastAttemptFailedKnot","LastAttemptFailedTime_s","Knots","PeakJointVelocity_rad_s", ...
    "PeakJointAcceleration_rad_s2","PeakEstimatedJerk_rad_s3","ContinuousLimitMargin_rad", ...
    "SeamRMS_mm","SeamMax_mm","TrueTimeRMS_mm","TrueTimeMax_mm","Float32ActivePayload_B", ...
    "CollidingKnots","CheckedKnots","CollidingTicks","CheckedTicks"];
for name = numericColumns
    cases.(name) = nan(height(cases),1);
end
folder = experimentRunFolder(root,"Experiment_06_Feasibility",runID);
writeBaselineJson(fullfile(folder,'configuration.json'),struct('archive',archive, ...
    'MATLAB',string(version),'startingRevision',"7f76988ac6ea727b5fe3af52ab3282ef74ab4689", ...
    'settings',archiveConfig.settings,'fullProbePeriods_ms',[10 5],'localSubsteps',10, ...
    'conditioningLength_m',1,'collisionScope',"line-05 all archived knots and 2 ms commands"));
diary(fullfile(folder,'execution.log'));
closeLog = onCleanup(@() diary('off'));
[robot,~,solve] = loadTrajectoryRobot();
probes = table();
branches = table();
attempts = table();
for k = 1:height(cases)
    id = cases.Case(k);
    fixture = fixtures(strcmp({fixtures.id},id));
    fixture.id = string(fixture.id);
    fixture.kind = string(fixture.kind);
    data = load(fullfile(archive,id,'plan.mat'),'plan');
    plan = data.plan;
    destination = fullfile(folder,id);
    mkdir(destination);
    if id=="line-05"
        playback = load(fullfile(archive,id,'command-data.mat'),'t','q','sampleTimes','collision');
        [samples,pairs,regions] = inspectArchivedLineCollision(robot,plan,playback,destination);
        cases.Outcome(k) = "RETAIN_COLLISION_NEGATIVE";
        knot = samples.Grid=="PlanningKnot";
        cases{k,{'CheckedKnots','CollidingKnots','CheckedTicks','CollidingTicks'}} = ...
            [nnz(knot),nnz(knot & samples.Collides),nnz(~knot),nnz(~knot & samples.Collides)];
        writetable(pairs,fullfile(folder,'collision-pairs.csv'));
        writetable(regions,fullfile(folder,'collision-regions.csv'));
    else
        bad = find(~plan.ikAccepted,1);
        assert(isscalar(bad) && bad>1 && bad==cases.OriginalFailedKnot(k), ...
            'Archived failure differs from the original case record.');
        [trace,available] = inspectRejectedInterval(id,plan,bad,robot,solve);
        first = trace.Probe=="OriginalFailedKnot";
        cases.OriginalFailedTime_s(k) = plan.t(bad);
        cases.FailedPoseBranches(k) = trace.Branches(first);
        cases.NearestCandidateStep_rad(k) = trace.NearestStep_rad(first);
        cases.PrecedingCondition(k) = trace.SeedCondition(first);
        probes = [probes;trace]; %#ok<AGROW>
        branches = [branches;available]; %#ok<AGROW>
        if id=="circle-05"
            cases.Outcome(k) = "ORIGINAL_POSE_REJECTED";
        else
            local = trace.Probe=="Sequential";
            cases.LocalReachedOriginalKnot(k) = all(trace.Accepted(local));
            [study,trial] = studyFinerPlanning(fixture,plan,archiveConfig.settings,destination);
            attempts = [attempts;trial]; %#ok<AGROW>
            cases.LastAttemptPeriod_ms(k) = trial.Period_ms(end);
            cases.LastAttemptFailedKnot(k) = trial.FirstFailedKnot(end);
            cases.LastAttemptFailedTime_s(k) = trial.FirstFailedTime_s(end);
            cases.LastAttemptReason(k) = trial.Reason(end);
            cases.Outcome(k) = "FULL_PATH_STILL_REJECTED";
            if ~isempty(study)
                cases.Outcome(k) = "FULL_PATH_IK_RECOVERED";
                cases.AdoptedStudyPeriod_ms(k) = trial.Period_ms(end);
                cases.PlaybackStatus(k) = study.Status;
                for name = numericColumns(ismember(numericColumns,string(study.Properties.VariableNames)))
                    cases.(name)(k) = study.(name);
                end
            end
        end
    end
    fprintf('%s %s\n',id,cases.Outcome(k));
end
writetable(cases,fullfile(folder,'case-results.csv'));
writetable(probes,fullfile(folder,'ik-probes.csv'));
writetable(branches,fullfile(folder,'ik-branches.csv'));
writetable(attempts,fullfile(folder,'planning-attempts.csv'));
focused = verifyFeasibilityStudy(cases,probes,branches,attempts,samples,pairs,regions,playback,archiveConfig);
writetable(focused,fullfile(folder,'focused-verification.csv'));
assert(all(focused.Passed),'A focused Experiment 06 check failed.');
plotFeasibilityEvidence(folder);
end
