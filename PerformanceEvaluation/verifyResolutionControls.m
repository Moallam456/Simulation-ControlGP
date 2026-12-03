function verifyResolutionControls(plan,reference)
%VERIFYRESOLUTIONCONTROLS Compare fixture and physical profiles across dt.
tol = 1e-12;
assert(isequal(plan.path,reference.path,reference.path) && isequal(plan.startJoints,reference.startJoints), ...
    'Changing the planner period changed the seam or initial joints.');
assert(isequal(plan.poseDesired(:,:,[1 end]),reference.poseDesired(:,:,[1 end])), ...
    'Initial or final desired pose changed.');
for k = 1:numel(plan.profiles)
    p = plan.profiles(k);
    ref = reference.profiles(k);
    assert(max(abs([p.length-ref.length;p.info.segmentDurations-ref.info.segmentDurations]))<=tol && ...
        abs(p.time(end)-ref.time(end))<=tol, 'Physical profile or segment boundary changed.');
end
% The two curved fixtures and multi-segment have constant orientation.
if isfield(plan,'arc') || numel(plan.profiles)>1
    assert(max(abs(plan.poseDesired(1:3,1:3,:)-reference.poseDesired(1:3,1:3,1)),[],'all')<=tol, ...
        'Desired orientation policy changed.');
else
    % Verify the line's shortest-path quaternion interpolation at normalized progress.
    N = size(plan.poseDesired,3);
    initial = reference.poseDesired(1:3,1:3,1);
    axisAngle = rotm2axang(initial.'*reference.poseDesired(1:3,1:3,end));
    relative = axang2rotm([repmat(axisAngle(1:3),N,1),axisAngle(4)*plan.profiles.progress]);
    assert(max(abs(plan.poseDesired(1:3,1:3,:)-pagemtimes(initial,relative)),[],'all')<=tol, ...
        'Line orientation as a function of progress changed.');
end
end
