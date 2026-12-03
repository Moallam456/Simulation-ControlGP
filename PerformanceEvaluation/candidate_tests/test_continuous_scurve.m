function tests=test_continuous_scurve
tests=functiontests(localfunctions);
end

function testProfilesAndKnots(test)
cases=[1 2 10; .5 4 4; 3 1 4; 10 10 1; 1 1 1];
for k=1:size(cases,1)
    x=cases(k,:);
    [t,s,v,a,~,info]=sCurveTimeScaling(x(1),x(2),x(3),.037);
    [p,dp,ddp]=evaluateSCurveReference(info,t);
    verifyEqual(test,p,s,'AbsTol',1e-12);
    verifyEqual(test,dp,v,'AbsTol',1e-12);
    verifyEqual(test,ddp,a,'AbsTol',1e-12);
    verifyEqual(test,[p(1),p(end),dp([1 end]),ddp([1 end])],[0 1 0 0 0 0]);

    active=find(info.segmentDurations>0);
    h=info.segmentDurations(active);
    j=info.phaseJerk(active);
    prevA=info.phaseAcceleration(active);
    prevV=info.phaseVelocity(active);
    prevS=info.phaseProgress(active);
    left=[prevS+h.*(prevV+h.*(.5*prevA+h.*j/6)), ...
        prevV+h.*(prevA+.5*j.*h),prevA+j.*h];
    boundary=[info.phaseStart_s(active(2:end));info.T];
    [aS,aV,aA]=evaluateSCurveReference(info,boundary);
    verifyEqual(test,left,[aS,aV,aA],'AbsTol',1e-12);
    [~,~,~,jRight]=evaluateSCurveReference(info,info.phaseStart_s(active));
    verifyEqual(test,jRight,info.phaseJerk(active));

    % Remove newly exposed fields to exercise the archived profile adapter.
    archive=rmfield(info,{'phaseStart_s','phaseProgress','phaseVelocity','phaseAcceleration','phaseJerk'});
    [ap,av,aa]=evaluateSCurveReference(archive,t);
    verifyEqual(test,[ap,av,aa],[p,dp,ddp]);
    [holdP,holdV,holdA,holdJ]=evaluateSCurveReference(info,[-.1 info.T+.001]);
    verifyEqual(test,[holdP,holdV,holdA,holdJ],[0 1 0 0 0 0 0 0]);
end
end

function testShortTailAndIndependentGrid(test)
[~,~,~,~,~,coarse]=sCurveTimeScaling(1,2,10,.05);
[~,~,~,~,~,fine]=sCurveTimeScaling(1,2,10,.0023);
t=linspace(0,coarse.T,107);
[s,v,a]=evaluateSCurveReference(coarse,t);
[other,ov,oa]=evaluateSCurveReference(fine,t);
verifyEqual(test,[other,ov,oa],[s,v,a],'AbsTol',1e-13);
end
