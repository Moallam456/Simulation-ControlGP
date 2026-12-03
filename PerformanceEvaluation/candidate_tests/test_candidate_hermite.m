function tests=test_candidate_hermite
tests=functiontests(localfunctions);
end

function testCrossedIntervalsAndHold(test)
for kind={'double','single'}
    precision=kind{1};
    plan.t=[0;.0003;.0007;.0011;.0027;.0031];
    plan.q=[sin(400*plan.t),1+plan.t,cos(600*plan.t)];
    slopes=[400*cos(400*plan.t),ones(size(plan.t)),-600*sin(600*plan.t)];
    stops=[1 3 6];
    [k,full]=candidateHermiteKnots(plan,slopes,stops,precision);
    t=[0;.002;.003;.004];
    [q,v,a,j,trace]=evaluateActiveHermite(k,t);
    [f,fv,fa,fj]=candidatePrecomputedCommands(full,t);
    for item={q,f,v,fv,a,fa,j,fj}, verifyClass(test,item{1},precision); end
    scale=max(1,max(abs(double([f fv fa fj])),[],'all'));
    verifyLessThanOrEqual(test,max(abs(double([q v a j])-double([f fv fa fj])),[],'all'), ...
        64*double(eps(precision))*scale);
    verifyEqual(test,trace.transitions,[0;3;1;0]);
    verifyEqual(test,q(end,:),k.q(end,:));
    verifyEqual(test,[v(end,:) a(end,:) j(end,:)],zeros(1,9,precision));
    [at,atV]=evaluateActiveHermite(k,k.t);
    verifyEqual(test,at,k.q);
    verifyEqual(test,atV(stops,:),zeros(numel(stops),3,precision));
    s=candidateActiveInterval(k,1);
    verifySize(test,s.coefficients,[3 4]);
    verifyEqual(test,sort(fieldnames(s)),sort({'coefficients';'h';'i';'start'}));
    audit=auditCandidatePrecision(k,full);
    verifyTrue(test,all(audit.MATLABClass==precision));
end
end

function testCoalescedSingleTimestamps(test)
plan.t=[20;20+1e-8];
plan.q=[0;1];
verifyError(test,@() candidateHermiteKnots(plan,[1;1],[],'single'), ...
    'Candidate:CoalescedTimestamps');
end
