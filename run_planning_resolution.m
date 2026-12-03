function runFolder = run_planning_resolution(runID,kinds,periodMs,repeats)
%RUN_PLANNING_RESOLUTION Run Experiment 02 with the position baseline planner.
arguments
    runID (1,1) string = ""
    kinds (1,:) string {mustBeMember(kinds,["line","arc","circle","multi"])} = ["line","arc","circle","multi"]
    periodMs (1,:) double {mustBeMember(periodMs,[50 20 10 5 2])} = [50 20 10 5 2]
    repeats (1,1) double {mustBeInteger,mustBeGreaterThanOrEqual(repeats,3)} = 3
end
root = fileparts(mfilename('fullpath'));
oldPath = path;
cleanup = onCleanup(@() path(oldPath));
trajectory = fullfile(root,'Control','Trajectory');
addpath(fullfile(root,'PerformanceEvaluation'),trajectory,fullfile(trajectory,'Pipeline'), ...
    fullfile(trajectory,'TimeScaling'),fullfile(root,'Final_Architecture'),'-begin');
runFolder = experimentRunFolder(root,"Experiment_02_PlanningResolution",runID);
mkdir(fullfile(runFolder,'comparison'));
diary(fullfile(runFolder,'execution.log'));
logCleanup = onCleanup(@() diary('off'));
writeBaselineJson(fullfile(runFolder,'configuration.json'),struct('method',"linear", ...
    'periodMs',periodMs,'trajectories',kinds,'planningRepeats',repeats, ...
    'sourceAnchor',"4e32d81652ae44dc34def27de4620148537abcd2",'MATLAB',string(version)));
summary = table();
for kind = kinds
    reference = [];
    for ms = periodMs
        folder = fullfile(runFolder,kind,ms+"ms");
        mkdir(folder);
        settings = struct('Speed',.10,'Acceleration',.25,'Jerk',1,'PlanningPeriod',ms/1000, ...
            'ArcLengthSpacing',.005,'Animate',false);
        row = experimentRow(kind,ms,"linear");
        writeBaselineJson(fullfile(folder,'configuration.json'),settings);
        try
            if isempty(reference)
                % An unmeasured 50 ms warm-up also supplies the fixed geometry fixture.
                evalc('[reference,~] = planPositionBaseline(kind,settingsForWarmup(settings));');
            end
            planning = nan(repeats,2);
            for k = 1:repeats
                % The planner's internal clocks exclude model import, FK metrics and plotting.
                evalc('[plan,robot] = planPositionBaseline(kind,settings);');
                planning(k,:) = [plan.planningSeconds,sum(plan.ikSeconds,'omitnan')];
                if ~all(plan.ikAccepted), break; end
            end
            writetable(array2table(planning,'VariableNames',{'Planning_s','IK_s'}), ...
                fullfile(folder,'planner-timing.csv'));
            row.Knots = numel(plan.t);
            row.IKAccepted = sum(plan.ikAccepted);
            row.PlanningMedian_s = median(planning(:,1),'omitnan');
            row.PlanningRange_s = max(planning(:,1))-min(planning(:,1));
            row.IKMedian_s = median(planning(:,2),'omitnan');
            row.IKRange_s = max(planning(:,2))-min(planning(:,2));
            prepared = struct('plan',plan,'robot',robot);
            row.Status = evaluatePositionBaseline(kind,settings,folder,false,prepared);
            if row.Status == "PASS"
                verifyResolutionControls(plan,reference);
                saved = load(fullfile(folder,'data.mat'),'d','r');
                % The original numerical planner estimate is retained in saved.d.
                row = evaluateCommandResolution(folder,row,plan,robot,saved,@prepareLinearJointCommands,@evaluateLinearJointCommands);
            end
        catch failure
            row.Status = "ERROR";
            writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(folder,'experiment-error.txt'));
            fprintf(2,'%s %g ms: %s\n',kind,ms,failure.message);
        end
        writelines(row.Status,fullfile(folder,'status.txt'));
        writetable(row,fullfile(folder,'experiment-metrics.csv'));
        summary = [summary;row]; %#ok<AGROW>
        writetable(summary,fullfile(runFolder,'comparison','summary.csv'));
        fprintf('%s %g ms %s (%g/%g IK)\n',kind,ms,row.Status,row.IKAccepted,row.Knots);
    end
end
writetable(resolutionMemoryTable(summary),fullfile(runFolder,'comparison','memory.csv'));
plotResolutionExperiment(runFolder,summary);
end

function x = settingsForWarmup(x)
x.PlanningPeriod = .05;
end
