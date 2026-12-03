function folder = experimentRunFolder(root,experiment,runID)
%EXPERIMENTRUNFOLDER Create a new experiment archive.
if strlength(runID)==0
    [~,suffix] = fileparts(tempname);
    runID = string(datetime('now','TimeZone','Africa/Cairo','Format','yyyyMMdd_HHmmss'))+"_"+suffix;
end
assert(~isempty(regexp(runID,'^[A-Za-z0-9_-]+$','once')),'Invalid experiment run ID.');
folder = fullfile(root,'performance-results',experiment,runID);
assert(~isfolder(folder),'Experiment run already exists.');
mkdir(folder);
end
