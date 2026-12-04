function report=probeWorkspaceRejection(folder)
%PROBEWORKSPACEREJECTION Resample one failed interval without altering the fixture.
caseID="circle-03";
data=load(fullfile(folder,caseID,'plan.mat'),'plan');
plan=data.plan;
bad=find(~plan.ikAccepted,1);
assert(~isempty(bad) && bad>1,'The selected interval has no accepted preceding knot.');
[~,~,solve]=loadTrajectoryRobot();
seed=plan.q(bad-1,:).';
query=linspace(plan.t(bad-1),plan.t(bad),7).';
query=query(2:end);
[p,R]=continuousCartesianReference(plan,query);
positions=nan(numel(query),numel(seed));
accepted=false(size(query));
step=nan(size(query));
reason=repmat("NOT_ATTEMPTED_AFTER_REJECTION",size(query));
for i=1:numel(query)
    target=eye(4);
    target(1:3,4)=p(i,:).';
    target(1:3,1:3)=R(:,:,i);
    [q,info]=solve(target,seed);
    if ~info.success
        reason(i)=string(info.message);
        break
    end
    accepted(i)=true;
    reason(i)="";
    positions(i,:)=q.';
    step(i)=max(abs(q-seed));
    seed=q;
end
report=table(repmat(caseID,numel(query),1),repmat(bad,numel(query),1),query,accepted,step,reason, ...
    'VariableNames',{'Case','OriginalFailedKnot','ProbeTime_s','Accepted','MaxJointStep_rad','Reason'});
writetable(report,fullfile(folder,'rejection-probe.csv'));
save(fullfile(folder,'rejection-probe.mat'),'query','positions','accepted','step');
end
