function tests = test_hermite_commands
tests = functiontests(localfunctions);
end

function testConstant(test)
t = [0;.08;.5]; q = repmat([2,-1,4],3,1);
[p,v,a,j] = cubicHermiteJointInterpolation(t,q,zeros(size(q)),[0;.02;.1;.5]);
verifyEqual(test,p,repmat(q(1,:),4,1));
verifyEqual(test,[v,a,j],zeros(4,9));
end

function testLinear(test)
t = [.3;.7;1.3]; x = [.3;.55;.7;1;1.3];
v = [1,-3]; q = t*v+[0,2];
[p,qd,a,j] = cubicHermiteJointInterpolation(t,q,repmat(v,3,1),x);
verifyEqual(test,p,x*v+[0,2],'AbsTol',1e-13);
verifyEqual(test,qd,repmat(v,5,1),'AbsTol',1e-13);
verifyLessThan(test,max(abs([a,j]),[],'all'),1e-12);
end

function testKnownCubic(test)
t = [0;.13;.4;1.1]; x = [0;.04;.13;.23;.8;1.1];
f = @(z) [z.^3-2*z.^2+2*z,4-3*z.^3];
g = @(z) [3*z.^2-4*z+2,-9*z.^2];
[p,v,a,j] = cubicHermiteJointInterpolation(t,f(t),g(t),x);
verifyEqual(test,p,f(x),'AbsTol',1e-12);
verifyEqual(test,v,g(x),'AbsTol',1e-12);
verifyEqual(test,a,[6*x-4,-18*x],'AbsTol',1e-11);
verifyEqual(test,j,repmat([6,-18],numel(x),1),'AbsTol',1e-10);
end

function testKnotsAndVelocityContinuity(test)
t = [0;.1;.18;.6]; q = [1 0;2 3;-1 6;6 4]; v = [2 1;3 4;1 -2;6 7];
k = prepareHermiteJointCommands(t,q,v,[]);
[qp,vp] = evaluateHermiteJointCommands(k,t);
verifyEqual(test,qp,q);
verifyEqual(test,vp,v);
e = 1e-9;
[~,left] = evaluateHermiteJointCommands(k,t(2:end-1)-e);
[~,right] = evaluateHermiteJointCommands(k,t(2:end-1)+e);
verifyLessThan(test,max(abs(left-right),[],'all'),1e-5);
end

function testStopKnots(test)
t = [0;.2;.3;.7]; q = [0;1;1.5;2]; v = [1;3;7;2]; prior = v;
[p,actual] = cubicHermiteJointInterpolation(t,q,v,t,[1 2 4]);
verifyEqual(test,p,q);
verifyEqual(test,actual,[0;0;7;0]);
verifyEqual(test,v,prior);
end

function testInteriorExtrema(test)
t = [0;1]; q = [0;0]; v = [4;-4];
bounds = hermiteIntervalBounds(prepareHermiteJointCommands(t,q,v,[]));
verifyEqual(test,bounds.upper,1,'AbsTol',1e-12);
verifyEqual(test,bounds.overshoot,1,'AbsTol',1e-12);
verifyEqual(test,bounds.reversalCount,1);
% A true cubic with two stationary points inside the interval.
bounds = hermiteIntervalBounds(prepareHermiteJointCommands(t,q,[.5;.5],[]));
verifyEqual(test,bounds.lower,-sqrt(3)/36,'AbsTol',1e-12);
verifyEqual(test,bounds.upper,sqrt(3)/36,'AbsTol',1e-12);
verifyEqual(test,bounds.reversalCount,1);
end

function testInvalidTimes(test)
for t = {[0;0],[1;0],[NaN;1],[0;Inf]}
    verifyError(test,@() cubicHermiteJointInterpolation(t{1},[0;1],[0;0],0), ...
        'Hermite:InvalidTime');
end
verifyError(test,@() cubicHermiteJointInterpolation([0;1],[0;1],[0;0],1.1),'Hermite:QueryRange');
end
