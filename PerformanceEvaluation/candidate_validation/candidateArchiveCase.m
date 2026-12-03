function [base,cmd]=candidateArchiveCase(archive,kind)
%CANDIDATEARCHIVECASE Load the preferred archived case without repeating IK.
sub=fullfile(kind,'50ms');
base=load(fullfile(archive.linear,sub,'data.mat'),'plan','d');
cmd=load(fullfile(archive.cubic,sub,'command-data.mat'),'t','query','held','q','d','r', ...
    'vAnalytic','aAnalytic','jAnalytic','kernel','stopsTable');
assert(numel(cmd.stopsTable.KnotIndex)>=2 && base.plan.settings.PlanningPeriod==.05 && ...
    base.plan.settings.PositionCommandPeriod==.002,'Unexpected archived case.');
end
