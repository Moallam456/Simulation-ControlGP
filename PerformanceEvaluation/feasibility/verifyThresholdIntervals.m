function [intervals,cache] = verifyThresholdIntervals(id,plan,robot,solveDefault,threshold,folder,cache)
%VERIFYTHRESHOLDINTERVALS Check large steps in a complete or accepted-prefix plan.
acceptedKnots = nnz(plan.ikAccepted);
assert(all(plan.ikAccepted(1:acceptedKnots)),'Accepted IK knots must form a prefix.');
step = max(abs(diff(plan.q(1:acceptedKnots,:),1,1)),[],2);
large = find(step>.10)+1;
n = numel(large);
intervals = table(repmat(id,n,1),repmat(threshold,n,1),plan.t(large-1), ...
    plan.t(large),step(large-1),zeros(n,1),nan(n,1),nan(n,1),false(n,1), ...
    'VariableNames',{'Case','Threshold_rad','Start_s','End_s','CoarseStep_rad','DenseAccepted', ...
    'DenseMaxStep_rad','DenseEndpointMismatch_rad','SameBranch'});
denseTraces = cell(n,1);
denseBranches = cell(n,1);
for i = 1:n
    right = large(i);
    key = [plan.t(right),plan.q(right-1,:),plan.q(right,:)];
    [found,index] = ismember(key,cache.keys,'rows');
    if found
        trace = cache.traces{index};
        available = cache.branches{index};
        lastQ = cache.endJoints{index};
    else
        [trace,available,lastQ] = inspectRejectedInterval(id,plan,right,robot,solveDefault,true);
        cache.keys(end+1,:) = key;
        cache.traces{end+1} = trace;
        cache.branches{end+1} = available;
        cache.endJoints{end+1} = lastQ;
    end
    denseTraces{i} = trace;
    denseBranches{i} = available;
    intervals.DenseAccepted(i) = nnz(trace.Accepted);
    if any(trace.Accepted), intervals.DenseMaxStep_rad(i) = max(trace.SelectedStep_rad); end
    if ~isempty(lastQ)
        difference = max(abs(lastQ-plan.q(right,:)));
        intervals.DenseEndpointMismatch_rad(i) = difference;
        % Numerical agreement at the identical TCP pose and on the same branch.
        intervals.SameBranch(i) = difference<=1e-8;
    end
end
save(fullfile(folder,'dense-branch-detail.mat'),'denseTraces','denseBranches','intervals');
end
