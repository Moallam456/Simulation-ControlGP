function report = verifySCurveProfiles()
%VERIFYSCURVEPROFILES Assert known timing and continuous phase bounds.
% Rows are vMax, aMax, jMax, expected constant-acceleration and cruise flags.
cases = [1 2 10 1 1; .5 4 4 0 1; 3 1 4 1 0; 10 10 1 0 0; 1 1 1 0 0];
tol = 1e-10;
dt = .007;
durations = zeros(size(cases,1),1);
for k = 1:size(cases,1)
    [t,s,v,a,j,info] = sCurveTimeScaling(cases(k,1),cases(k,2),cases(k,3),dt);
    assert(all(isfinite([t s v a j])) && t(1)==0 && t(end)==info.T && ...
        all(diff(t)>0) && all(diff(t)<=dt+tol),'Invalid profile time grid.');
    assert(s(1)==0 && s(end)==1 && all(diff(s)>=-tol) && ...
        all(v([1 end])==0) && all(a([1 end])==0),'Invalid profile boundary conditions.');
    assert(all(v>=-tol & v<=cases(k,1)+tol) && all(abs(a)<=cases(k,2)+tol) && ...
        all(abs(j)<=cases(k,3)+tol),'Sampled tangential constraints violated.');
    assert((info.tConstantAcceleration>tol)==logical(cases(k,4)) && ...
        (info.tConstantVelocity>tol)==logical(cases(k,5)),'Unexpected profile regime.');
    state = [0;0;0];
    phaseJerk = cases(k,3)*[1 0 -1 0 -1 0 1];
    for phase = 1:7
        h = info.segmentDurations(phase);
        C = [1 h h^2/2;0 1 h;0 0 1];
        state = C*state + phaseJerk(phase)*[h^3/6;h^2/2;h];
        % Within a phase, acceleration is linear. Velocity has its
        % extrema at phase boundaries for these symmetric profiles.
        assert(state(2)>=-tol && state(2)<=cases(k,1)+tol && ...
            abs(state(3))<=cases(k,2)+tol,'Continuous phase constraints violated.');
    end
    assert(norm(state-[1;0;0],inf)<=tol,'Integrated terminal state is incorrect.');
    durations(k) = t(end);
end
report = table(cases(:,1),cases(:,2),cases(:,3),durations, ...
    'VariableNames',{'SpeedLimit','AccelerationLimit','JerkLimit','Duration_s'});
disp(report);
end
