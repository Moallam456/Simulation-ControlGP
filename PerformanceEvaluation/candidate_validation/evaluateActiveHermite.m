function [q,v,a,j,trace]=evaluateActiveHermite(knots,query)
%EVALUATEACTIVEHERMITE Stream one interval of coefficients at a time.
query=cast(query(:),'like',knots.t);
assert(~isempty(query) && all(isfinite(query)) && all(diff(query)>=0) && ...
    query(1)>=knots.t(1),'Command ticks must be finite, in order, and start in range.');
n=numel(knots.t);
q=zeros(numel(query),size(knots.q,2),'like',knots.q);
derivatives=nargout>=2;
if derivatives, v=q; a=q; j=q; end
if nargout>=5
    trace.interval=zeros(numel(query),1);
    trace.transitions=trace.interval;
end
state=candidateActiveInterval(knots,1);
for k=1:numel(query)
    x=query(k);
    [state,hops]=advanceCandidateInterval(state,knots,x);
    if x>knots.t(end)
        q(k,:)=knots.q(end,:);
    else
        if derivatives
            [q(k,:),v(k,:),a(k,:),j(k,:)]=candidateActivePolynomial(state,x);
        else
            q(k,:)=candidateActivePolynomial(state,x);
        end
        i=state.i;
        if x==knots.t(i) || (i==n-1 && x==knots.t(n))
            if x==knots.t(n), i=n; end
            q(k,:)=knots.q(i,:);
            if derivatives, v(k,:)=knots.v(i,:); end
        end
    end
    if nargout>=5
        trace.interval(k)=state.i;
        trace.transitions(k)=hops;
    end
end
end
