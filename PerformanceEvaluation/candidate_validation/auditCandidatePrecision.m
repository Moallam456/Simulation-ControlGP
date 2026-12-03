function report=auditCandidatePrecision(knots,kernel)
%AUDITCANDIDATEPRECISION Audit actual array and arithmetic result classes.
precision=class(knots.t);
state=candidateActiveInterval(knots,1);
two=cast(2,precision); three=cast(3,precision); six=cast(6,precision);
h=knots.t(2)-knots.t(1);
delta=knots.q(2,:)-knots.q(1,:);
b=h.*knots.v(1,:); endSlope=h.*knots.v(2,:);
c=three*delta-two*b-endSlope; d=-two*delta+b+endSlope;
query=knots.t(1)+h/two;
offset=query-state.start; u=offset/state.h;
stage1=c+u.*d; stage2=b+u.*stage1; stage3=knots.q(1,:)+u.*stage2;
velocityNumerator=b+u.*(two*c+three*u.*d);
accelerationNumerator=two*c+six*u.*d;
hSquared=h.^2; hCubed=h.^3;
[q,v,a,j]=candidateActivePolynomial(state,query);
items=whos('h','delta','b','endSlope','c','d','offset','u','stage1','stage2','stage3', ...
    'velocityNumerator','accelerationNumerator','hSquared','hCubed','q','v','a','j');
assert(all(string({items.class})==precision) && isa(state.coefficients,precision) && ...
    all(structfun(@(x) isa(x,precision),kernel)),'An arithmetic array changed precision.');
report=table(string({items.name}).',string({items.class}).','VariableNames',{'Intermediate','MATLABClass'});
end
