function checks=verifyWorkspaceDemonstrations(root,settings)
%VERIFYWORKSPACEDEMONSTRATIONS Compare to Experiment 02's frozen default arrays.
checks=table();
archive=fullfile(root,'performance-results','Experiment_02_PlanningResolution','r2025b_resolution_01');
for kind=["line","arc","circle","multi"]
    extra=evalc('[p,~]=planPositionBaseline(kind,settings);'); %#ok<NASGU>
    baseline=load(fullfile(archive,kind,'50ms','data.mat'),'plan');
    b=baseline.plan;
    d=[max(abs(p.t-b.t)),max(abs(p.poseDesired-b.poseDesired),[],'all'), ...
        max(abs(p.q-b.q),[],'all')];
    assert(all(p.ikAccepted) && all(d<=1e-12) && isequal(p.path,b.path), ...
        'Default demonstration differs from the archived revision.');
    request=struct('startJoints_rad',p.startJoints);
    if isfield(p,'taughtPoints')
        request.points_m=p.taughtPoints.';
    else
        request.points_m=p.waypoints;
    end
    extra=evalc('[taught,~]=planPositionBaseline(kind,settings,request);'); %#ok<NASGU>
    qd=max(abs(taught.q-p.q),[],'all');
    td=max(abs(taught.t-p.t));
    pd=max(abs(taught.poseDesired-p.poseDesired),[],'all');
    assert(all(taught.ikAccepted) && max([qd td pd])<=1e-12, ...
        'Supplying original taught inputs does not reproduce the default demonstration.');
    row=table(kind,"PASS",d(1),d(2),d(3),td,pd,qd,'VariableNames', ...
        {'Trajectory','Status','ArchiveTimeDelta_s','ArchivePoseDelta','ArchiveJointDelta_rad', ...
        'TaughtTimeDelta_s','TaughtPoseDelta','TaughtJointDelta_rad'});
    checks=[checks;row]; %#ok<AGROW>
end
end
