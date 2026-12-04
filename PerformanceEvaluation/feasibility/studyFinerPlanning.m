function [study,attempts] = studyFinerPlanning(fixture,original,settings,destination)
%STUDYFINERPLANNING Try the existing 10 ms planner and a 5 ms fallback.
attempts = table();
study = [];
for period = [10 5]
    settings.PlanningPeriod = period/1000;
    folder = fullfile(destination,compose('%dms',period));
    mkdir(folder);
    output = evalc('[plan,robot] = planPositionBaseline(fixture.kind,settings,fixture.request);');
    writelines(string(output),fullfile(folder,'planning.log'));
    % Compare on both time grids, independent of where the new knots fall.
    t = unique([original.t;plan.t]);
    [originalP,originalR,originalV] = continuousCartesianReference(original,t);
    [newP,newR,newV] = continuousCartesianReference(plan,t);
    dp = max(vecnorm(originalP-newP,2,2));
    dR = max(abs(originalR-newR),[],'all');
    dv = max(vecnorm(originalV-newV,2,2));
    assert(dp<1e-12 && dR<1e-12 && dv<1e-12 && ...
        abs(plan.t(end)-original.t(end))<1e-12,'The finer planner changed the continuous reference.');
    prepared = struct('plan',plan,'robot',robot);
    status = evaluatePositionBaseline(fixture.kind,settings,folder,false,prepared);
    bad = find(~plan.ikAccepted,1);
    badTime = NaN;
    reason = "";
    if isempty(bad)
        bad = NaN;
        study = workspaceCaseRow(fixture);
        study.Knots = numel(plan.t);
        study = evaluateWorkspaceCandidate(study,plan,robot,folder);
        if status~="PASS"
            study.Status = "PLANNING_NUMERICAL_VERIFICATION_FAILED";
            checks = readtable(fullfile(folder,'validation.csv'),'TextType','string');
            reason = strjoin(checks.Check(~logical(checks.Passed)),"; ");
        end
    else
        badTime = plan.t(bad);
        reason = string(plan.ikInfo{bad}.message);
    end
    attempt = table(fixture.id,period,status,numel(plan.t),nnz(plan.ikAccepted),bad, ...
        badTime,reason,dp,dR,dv,'VariableNames',{'Case','Period_ms','PlanningStatus', ...
        'Knots','AcceptedKnots','FirstFailedKnot','FirstFailedTime_s','Reason', ...
        'GeometryDelta_m','RotationMatrixMaxDelta','VelocityDelta_m_s'});
    attempts = [attempts;attempt]; %#ok<AGROW>
    if ~isempty(study), break; end
end
end
