function [q,qd,qdd,jerk] = cubicHermiteJointInterpolation(t,qKnots,vKnots,query,stopIndices)
%CUBICHERMITEJOINTINTERPOLATION Fit and evaluate an irregular joint knot grid.
% Interior knots use the interval to their right. The last knot uses the
% interval to its left. Queries must lie in range. End velocities are
% supplied by the caller; explicitly listed stop indices override to zero.
if nargin<5, stopIndices = []; end
kernel = prepareHermiteJointCommands(t,qKnots,vKnots,stopIndices);
[q,qd,qdd,jerk] = evaluateHermiteJointCommands(kernel,query);
end
