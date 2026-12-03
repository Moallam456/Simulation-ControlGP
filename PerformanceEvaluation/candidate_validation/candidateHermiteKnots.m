function [knots,precomputed] = candidateHermiteKnots(plan,velocities,stopIndices,precision)
%CANDIDATEHERMITEKNOTS Quantize the experimental payload once before evaluation.
knots.t=cast(plan.t(:),precision);
knots.q=cast(plan.q,precision);
knots.v=cast(velocities,precision);
knots.v(stopIndices,:)=cast(0,precision);
assert(all(diff(knots.t)>0),'Candidate:CoalescedTimestamps','Quantization coalesced two planning timestamps.');
if nargout>=2
    precomputed=prepareHermiteJointCommands(knots.t,knots.q,knots.v,[]);
    assert(all(structfun(@(x) isa(x,precision),precomputed)),'A precomputed array changed precision.');
end
end
