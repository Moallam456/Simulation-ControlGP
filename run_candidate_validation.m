function folder = run_candidate_validation(investigation,runID)
%RUN_CANDIDATE_VALIDATION Reuse Experiment 02/03 archives for Experiment 04.
arguments
    investigation (1,1) string {mustBeMember(investigation, ...
        ["continuous_reference","overshoot_analysis","float32_validation","active_interval_evaluation","comparison","all"])} = "all"
    runID (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
if runID==""
    [~,suffix] = fileparts(tempname);
    runID = "r2025b_"+suffix;
end
assert(~isempty(regexp(runID,'^[A-Za-z0-9_-]+$','once')),'Invalid run ID.');
folder = fullfile(root,'performance-results','Experiment_04_CandidateValidation',runID);
baselineRoot = fullfile(root,'performance-results');
archive.linear = fullfile(baselineRoot,'Experiment_02_PlanningResolution','r2025b_resolution_01');
archive.cubic = fullfile(baselineRoot,'Experiment_03_CubicHermite','r2025b_hermite_01');
oldPath = path;
cleanup = onCleanup(@() path(oldPath));
trajectory = fullfile(root,'Control','Trajectory');
performance = fullfile(root,'PerformanceEvaluation');
addpath(root,performance,fullfile(performance,'candidate_validation'), ...
    trajectory,fullfile(trajectory,'Pipeline'),fullfile(trajectory,'TimeScaling'),'-begin');
if ~isfolder(folder), mkdir(folder); end
manifest = fullfile(folder,'configuration.json');
if ~isfile(manifest)
    writeBaselineJson(manifest,struct('startingRevision',"6536b0ebcc37f80a74d91487a548ad7d8b16dfc5", ...
        'archive',archive,'MATLAB',string(version),'planningPeriod_s',.05,'commandPeriod_s',.002));
end
names = ["continuous_reference","overshoot_analysis","float32_validation","active_interval_evaluation","comparison"];
steps = ["runContinuousReferenceStudy","runOvershootStudy","runFloat32Study", ...
    "runActiveIntervalStudy","compareCandidateValidation"];
if investigation~="all", selected = find(names==investigation); else, selected = 1:numel(names); end
for k = selected
    dest = fullfile(folder,names(k));
    assert(~isfolder(dest),'Investigation already exists for this run ID.');
    mkdir(dest);
    diary(fullfile(dest,'execution.log'));
    logCleanup = onCleanup(@() diary('off'));
    fprintf('Experiment 04 / %s / %s\n',names(k),version);
    try
        feval(steps(k),dest,archive);
        writelines("PASS",fullfile(dest,'status.txt'));
    catch failure
        writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(dest,'error.txt'));
        writelines("FAIL",fullfile(dest,'status.txt'));
        rethrow(failure)
    end
    clear logCleanup
end
end
