function [state,transitions]=advanceCandidateInterval(state,knots,query)
%ADVANCECANDIDATEINTERVAL Move a monotonic cursor through crossed knots.
transitions=0;
last=numel(knots.t)-1;
while state.i<last && query>=knots.t(state.i+1)
    state=candidateActiveInterval(knots,state.i+1);
    transitions=transitions+1;
end
end
