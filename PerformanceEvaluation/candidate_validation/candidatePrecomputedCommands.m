function [q,v,a,j,held,query]=candidatePrecomputedCommands(kernel,t)
%CANDIDATEPRECOMPUTEDCOMMANDS Apply Experiment 03's endpoint hold in chosen precision.
clock=cast(t(:),'like',kernel.t);
held=clock>kernel.t(end);
query=min(clock,kernel.t(end));
if nargout==1
    q=evaluateHermiteJointCommands(kernel,query);
    return
end
[q,v,a,j]=evaluateHermiteJointCommands(kernel,query);
v(held,:)=0; a(held,:)=0; j(held,:)=0;
end
