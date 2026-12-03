function runs = start_performance(mode, options)
%START_PERFORMANCE Run the position-command trajectory baseline in MATLAB.
arguments
    mode (1,1) string {mustBeMember(mode,["tests","line","arc","circle","multi","all","interpolation"])} = "all"
    options.Speed (1,1) double {mustBePositive,mustBeFinite} = 0.10
    options.Acceleration (1,1) double {mustBePositive,mustBeFinite} = 0.25
    options.Jerk (1,1) double {mustBePositive,mustBeFinite} = 1.00
    options.PlanningPeriod (1,1) double {mustBePositive,mustBeFinite} = 0.05
    options.ArcLengthSpacing (1,1) double {mustBePositive,mustBeFinite} = 0.005
    options.Animate (1,1) logical = false
end
root = fileparts(mfilename('fullpath'));
trajectory = fullfile(root,'Control','Trajectory');
oldPath = path;
cleanup = onCleanup(@() path(oldPath));
addpath(root,trajectory,fullfile(trajectory,'TimeScaling'),fullfile(trajectory,'Pipeline'), ...
    fullfile(trajectory,'Testing'),fullfile(root,'PerformanceEvaluation'), ...
    fullfile(root,'Final_Architecture'),fullfile(root,'Final_Architecture','validation'),'-begin');
resultRoot = fullfile(root,'performance-results');
if ~isfolder(resultRoot), mkdir(resultRoot); end
folder = newFolder(resultRoot,mode);
if mode == "tests"
    runs = verifyPerformanceBaseline(folder);
    return
end

modes = mode;
if mode == "all" || mode == "interpolation"
    modes = ["line","arc","circle","multi"];
end
runs = table('Size',[numel(modes) 3],'VariableTypes',{'string','string','string'}, ...
    'VariableNames',{'Trajectory','Status','Folder'});
for k = 1:numel(modes)
    kind = modes(k);
    experiment = fullfile(folder,kind);
    mkdir(experiment);
    runs.Trajectory(k) = kind;
    runs.Folder(k) = experiment;
    try
        runs.Status(k) = evaluatePositionBaseline(kind,options,experiment,mode=="interpolation");
    catch failure
        runs.Status(k) = "ERROR";
        writelines(string(getReport(failure,'extended','hyperlinks','off')), ...
            fullfile(experiment,'error.txt'));
        fprintf(2,'%s: %s\n',kind,failure.message);
    end
    writelines(runs.Status(k),fullfile(experiment,'status.txt'));
end
writetable(runs,fullfile(folder,'run-status.csv'));
disp(runs);
assert(all(runs.Status == "PASS"),'Performance:RunFailed','See %s for results and failures.',folder);
end

function folder = newFolder(root,mode)
[~,uniqueID] = fileparts(tempname(root));
stamp = string(datetime('now','TimeZone','Africa/Cairo','Format','yyyyMMdd_HHmmss_SSS'));
folder = fullfile(root,stamp+"_"+mode+"_"+uniqueID);
mkdir(folder);
end
