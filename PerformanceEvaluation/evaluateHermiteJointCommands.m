function [q,qd,qdd,jerk] = evaluateHermiteJointCommands(kernel,query,interval)
%EVALUATEHERMITEJOINTCOMMANDS Horner evaluation and analytical derivatives.
% The optional interval index supports cached-interval timing and one-sided checks.
query = query(:);
useKnotValues = nargin<3;
if useKnotValues
    assert(all(isfinite(query)) && all(query>=kernel.t(1) & query<=kernel.t(end)), ...
        'Hermite:QueryRange','Queries must lie within the planning interval.');
    interval = discretize(query,kernel.t);
end
duration = kernel.h(interval);
u = (query-kernel.t(interval))./duration;
C = kernel.coefficients(interval,:,:);
q = C(:,:,1)+u.*(C(:,:,2)+u.*(C(:,:,3)+u.*C(:,:,4)));
% Assign original knot positions exactly, including the terminal knot.
atStart = query==kernel.t(interval);
atEnd = query==kernel.t(interval+1);
q(atStart,:) = kernel.q(interval(atStart),:);
q(atEnd,:) = kernel.q(interval(atEnd)+1,:);
if nargout>=2
    qd = (C(:,:,2)+u.*(2*C(:,:,3)+3*u.*C(:,:,4)))./duration;
    if useKnotValues
        qd(atStart,:) = kernel.velocities(interval(atStart),:);
        qd(atEnd,:) = kernel.velocities(interval(atEnd)+1,:);
    end
end
if nargout>=3
    qdd = (2*C(:,:,3)+6*u.*C(:,:,4))./duration.^2;
end
if nargout>=4
    jerk = 6*C(:,:,4)./duration.^3;
end
end
