function [q,qd,qdd,jerk] = evaluateLinearJointCommands(kernel,query,interval)
%EVALUATELINEARJOINTCOMMANDS Original linear position interpolation.
if nargin<3
    q = interp1(kernel.t,kernel.q,query,'linear');
    if nargout<2, return; end
    interval = discretize(query,kernel.t);
else
    q = kernel.q(interval,:) + (query-kernel.t(interval)).*kernel.slope(interval,:);
end
qd = kernel.slope(interval,:);
qdd = zeros(size(qd));
jerk = qdd;
end
