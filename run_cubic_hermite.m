function runFolder = run_cubic_hermite(linearFolder,runID)
%RUN_CUBIC_HERMITE Run Experiment 03 using the exact archived IK knots from Experiment 02.
arguments
    linearFolder (1,1) string
    runID (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
oldPath = path;
cleanup = onCleanup(@() path(oldPath));
trajectory = fullfile(root,'Control','Trajectory');
addpath(fullfile(root,'PerformanceEvaluation'),fullfile(trajectory,'Pipeline'), ...
    fullfile(root,'Final_Architecture'),'-begin');
linear = readtable(fullfile(linearFolder,'comparison','summary.csv'),'TextType','string');
assert(all(linear.Method=="linear") && all(linear.Status~="PENDING"),'Invalid linear run manifest.');
runFolder = experimentRunFolder(root,"Experiment_03_CubicHermite",runID);
mkdir(fullfile(runFolder,'comparison'));
diary(fullfile(runFolder,'execution.log'));
logCleanup = onCleanup(@() diary('off'));
testFolder = fullfile(root,'PerformanceEvaluation','experiment_tests');
tests = runtests(testFolder);
assert(all([tests.Passed]),'Hermite verification tests failed.');
testReport = table(string({tests.Name}).',[tests.Passed].',[tests.Duration].', ...
    'VariableNames',{'Test','Passed','Duration_s'});
writetable(testReport,fullfile(runFolder,'verification.csv'));
[~,linearRunID] = fileparts(linearFolder);
writeBaselineJson(fullfile(runFolder,'configuration.json'),struct('method',"cubic Hermite", ...
    'linearRunID',linearRunID,'MATLAB',string(version),'sourceAnchor',"4e32d81652ae44dc34def27de4620148537abcd2"));
[robot,~,~] = loadTrajectoryRobot();
summary = table();
for k = 1:height(linear)
    kind = linear.Trajectory(k);
    ms = linear.Planning_ms(k);
    subpath = fullfile(kind,ms+"ms");
    folder = fullfile(runFolder,subpath);
    mkdir(folder);
    row = experimentRow(kind,ms,"cubic");
    sameFields = {'Knots','IKAccepted','PlanningMedian_s','PlanningRange_s','IKMedian_s','IKRange_s'};
    row(:,sameFields) = linear(k,sameFields);
    if linear.Status(k)~="PASS"
        row.Status = "BLOCKED_BY_LINEAR";
        writelines(linear.Status(k),fullfile(folder,'upstream-status.txt'));
    else
        try
            base = fullfile(linearFolder,subpath);
            saved = load(fullfile(base,'data.mat'),'plan','d','r');
            writeBaselineJson(fullfile(folder,'configuration.json'),struct('plan',saved.plan.settings, ...
                'method',"cubic Hermite",'linearRunID',linearRunID,'archive',subpath));
            row.Status = "PASS";
            row = evaluateCommandResolution(folder,row,saved.plan,robot,saved, ...
                @prepareHermiteJointCommands,@evaluateHermiteJointCommands);
            if row.MaxStopSpeed_rad_s>1e-12 || row.VelocityJump_rad_s>1e-12
                row.Status = "CONTINUITY_FAILURE";
            end
            linearGrid = load(fullfile(base,'command-data.mat'),'t','q');
            cubicGrid = load(fullfile(folder,'command-data.mat'),'t','q');
            assert(isequal(linearGrid.t,cubicGrid.t),'The command grids differ.');
            shared = ismembertol(linearGrid.t,saved.plan.t,1e-12,'DataScale',1);
            assert(max(abs(linearGrid.q(shared,:)-cubicGrid.q(shared,:)),[],'all')<=1e-12, ...
                'The two interpolation methods disagree at a common knot.');
        catch failure
            row.Status = "ERROR";
            writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(folder,'experiment-error.txt'));
            fprintf(2,'%s %g ms: %s\n',kind,ms,failure.message);
        end
    end
    writelines(row.Status,fullfile(folder,'status.txt'));
    writetable(row,fullfile(folder,'experiment-metrics.csv'));
    summary = [summary;row]; %#ok<AGROW>
    writetable(summary,fullfile(runFolder,'comparison','summary.csv'));
    fprintf('%s %g ms %s, overshoot %.6g rad, reversals %g\n',kind,ms,row.Status,row.Overshoot_rad,row.ReversalIntervals);
end
writetable(resolutionMemoryTable(summary),fullfile(runFolder,'comparison','memory.csv'));
end
