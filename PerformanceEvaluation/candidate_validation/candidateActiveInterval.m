function state=candidateActiveInterval(knots,i)
%CANDIDATEACTIVEINTERVAL Prepare only the active six-joint polynomial.
state.i=i;
state.start=knots.t(i);
state.h=knots.t(i+1)-state.start;
delta=knots.q(i+1,:)-knots.q(i,:);
left=state.h.*knots.v(i,:);
right=state.h.*knots.v(i+1,:);
two=cast(2,'like',delta); three=cast(3,'like',delta);
state.coefficients=[knots.q(i,:).',left.',(three*delta-two*left-right).',(-two*delta+left+right).'];
end
