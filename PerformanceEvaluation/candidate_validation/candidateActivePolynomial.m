function [q,v,a,j]=candidateActivePolynomial(state,query)
%CANDIDATEACTIVEPOLYNOMIAL Horner evaluation in the stored arithmetic class.
C=state.coefficients;
u=(query-state.start)/state.h;
q=(C(:,1)+u.*(C(:,2)+u.*(C(:,3)+u.*C(:,4)))).';
if nargout>=2
    two=cast(2,'like',u); three=cast(3,'like',u);
    v=((C(:,2)+u.*(two*C(:,3)+three*u.*C(:,4)))/state.h).';
end
if nargout>=3
    six=cast(6,'like',u);
    a=((two*C(:,3)+six*u.*C(:,4))/state.h.^2).';
end
if nargout>=4
    j=(six*C(:,4)/state.h.^3).';
end
end
