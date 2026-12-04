function folder=run_workspace_robustness(runID)
%RUN_WORKSPACE_ROBUSTNESS Exercise fixed taught-path inputs with the preferred configuration.
arguments
    runID (1,1) string = ""
end
root=fileparts(mfilename('fullpath'));
previousPath=path;
restorePath=onCleanup(@() path(previousPath));
trajectory=fullfile(root,'Control','Trajectory');
performance=fullfile(root,'PerformanceEvaluation');
addpath(root,trajectory,fullfile(trajectory,'Pipeline'),fullfile(trajectory,'TimeScaling'), ...
    performance,fullfile(performance,'candidate_validation'),fullfile(performance,'workspace_robustness'), ...
    fullfile(root,'Final_Architecture','collision_analysis'),'-begin');
folder=experimentRunFolder(root,"Experiment_05_WorkspaceRobustness",runID);
diary(fullfile(folder,'execution.log'));
endLog=onCleanup(@() diary('off'));
settings=struct('Speed',.10,'Acceleration',.25,'Jerk',1,'PlanningPeriod',.05, ...
    'ArcLengthSpacing',.005,'Animate',false);
writeBaselineJson(fullfile(folder,'configuration.json'),struct('startingRevision', ...
    "824e86e046d8265fcbf835386518a1f4ee664bde",'MATLAB',string(version), ...
    'settings',settings,'commandPeriod_s',.002,'playback',"active Hermite float32", ...
    'fixtureSelection',"fixed seed table and deterministic offsets; no random seed", ...
    'conditioningLength_m',1,'collisionScope',"sampled self-collision; no station or swept clearance"));
[~,tcpFK,~]=loadTrajectoryRobot();
fixtures=workspaceRobustnessFixtures(tcpFK);
assert(numel(fixtures)==30 && numel(unique([fixtures.id]))==30 && ...
    nnz([fixtures.expected]=="candidate")==24,'Unexpected fixture coverage.');
writeBaselineJson(fullfile(folder,'fixtures.json'),fixtures);
demos=verifyWorkspaceDemonstrations(root,settings);
writetable(demos,fullfile(folder,'demonstration-verification.csv'));
rows=table();
for k=1:numel(fixtures)
    fixture=fixtures(k);
    destination=fullfile(folder,fixture.id);
    mkdir(destination);
    row=workspaceCaseRow(fixture);
    row.StartReach_m=norm(fixture.request.points_m(1,:));
    row.EndReach_m=norm(fixture.request.points_m(end,:));
    if fixture.kind=="circle", row.EndReach_m=row.StartReach_m; end
    acceptedPlan=false;
    startedScoring=false;
    try
        output=evalc('[plan,robot]=planPositionBaseline(fixture.kind,settings,fixture.request);');
        writelines(string(output),fullfile(destination,'planning.log'));
        row.Knots=numel(plan.t);
        row.IKSuccesses=nnz(plan.ikAccepted);
        row.PlanningDuration_s=plan.t(end)-plan.t(1);
        row.PlanningComputation_s=plan.planningSeconds;
        row.PathLength_m=sum([plan.profiles.length]);
        acceptedPlan=all(plan.ikAccepted);
        prepared=struct('plan',plan,'robot',robot);
        if ~acceptedPlan
            index=find(~plan.ikAccepted,1);
            row.FirstFailedSample=index;
            row.Reason=string(plan.ikInfo{index}.message);
            if index>1
                delta=diff(plan.q(1:index-1,:),1,1);
                if ~isempty(delta), row.PlanMaxJointStep_rad=max(abs(delta),[],'all'); end
            end
            row.Status="UNEXPECTED_PLANNING_REJECTION";
            if fixture.expected=="IK_FAILURE" || (fixture.expected=="CONTINUITY_REJECTION" && ...
                    contains(row.Reason,'preceding sample'))
                row.Status="EXPECTED_REJECTION";
            end
            evaluatePositionBaseline(fixture.kind,settings,destination,false,prepared);
        else
            startedScoring=true;
            status=evaluatePositionBaseline(fixture.kind,settings,destination,false,prepared);
            if status=="PASS"
                row=evaluateWorkspaceCandidate(row,plan,robot,destination);
                if fixture.expected~="candidate"
                    row.Status="UNEXPECTED_ACCEPTANCE";
                    row.Reason="Invalid fixture passed planning.";
                end
            else
                validation=readtable(fullfile(destination,'validation.csv'),'TextType','string');
                rejected=load(fullfile(destination,'data.mat'),'r');
                row.MaxFKPositionResidual_mm=rejected.r.summary.TrackingMax_mm;
                row.MaxFKOrientationResidual_deg=rejected.r.summary.OrientationMax_deg;
                row.PlanMaxJointStep_rad=rejected.r.summary.MaxJointIncrement_rad;
                row.Status="NUMERICAL_VERIFICATION_FAILURE";
                row.Reason=strjoin(validation.Check(~logical(validation.Passed)),"; ");
            end
        end
    catch failure
        writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(destination,'error.txt'));
        row.Reason=string(failure.identifier)+" "+string(failure.message);
        if string(failure.identifier)==fixture.expected
            row.Status="EXPECTED_REJECTION";
        elseif startedScoring || acceptedPlan
            row.Status="NUMERICAL_VERIFICATION_FAILURE";
        elseif startsWith(string(failure.identifier),"TrajectoryInput:")
            row.Status="UNEXPECTED_PLANNING_REJECTION";
        else
            row.Status="NUMERICAL_VERIFICATION_FAILURE";
        end
    end
    writelines(row.Status,fullfile(destination,'status.txt'));
    rows=[rows;row]; %#ok<AGROW>
    writetable(rows,fullfile(folder,'case-results.csv'));
    fprintf('%s %s (%g/%g IK samples)\n',row.Case,row.Status,row.IKSuccesses,row.Knots);
end
assert(height(rows)==numel(fixtures) && all(rows.Status~="NOT_RUN"),'Incomplete fixture coverage.');
writetable(verifyWorkspaceResults(rows,demos),fullfile(folder,'focused-verification.csv'));
plotWorkspaceRobustness(folder,fixtures,rows);
end
