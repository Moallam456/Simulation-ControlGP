function positionInterpolationDiagnostic(folder,plan,model,tcp,sampledPath)
%POSITIONINTERPOLATIONDIAGNOSTIC Analyze hypothetical 2 ms joint commands.
folder = fullfile(folder,'interpolation');
mkdir(folder);
period = plan.settings.PositionCommandPeriod;
t = (0:ceil(plan.t(end)/period)).'*period;
queryTime = min(t,plan.t(end));
q = interp1(plan.t,plan.q,queryTime,'linear');
assert(all(abs(diff(t)-period)<=1e-12) && all(isfinite(q),'all') && ...
    max(abs(q(end,:)-plan.q(end,:)))<=1e-12,'Invalid interpolated position-command grid.');
pDesired = interp1(plan.t,plan.pDesired,queryTime,'linear');
d = pe.fromReference(model,t,q,pDesired,plan.path,tcp);
r = pe.evaluate(d);
r.summary.SampleCount = numel(t);
r.summary.CommandPeriod_s = period;
r.summary.EndpointHold_s = t(end)-plan.t(end);
sampledGeometry_mm = 1000*pe.pathDistance(d.pActual,sampledPath);
r.summary.SampledGeometryMax_mm = max(sampledGeometry_mm);
writetable(r.summary,fullfile(folder,'summary.csv'));
save(fullfile(folder,'data.mat'),'d','r','sampledGeometry_mm','queryTime','t','q');
assumptions = ["Hypothetical linear interpolation of raw position knots on a uniform 2 ms grid."; ...
    "The first command tick after the planned end holds the endpoint."; ...
    "Tracking residual compares command FK with linearly interpolated planned Cartesian knots."; ...
    "Geometry uses the true intended seam. Sampled geometry uses the planner waypoint polyline."; ...
    "Controller and motor behavior are outside this diagnostic."];
writelines(assumptions,fullfile(folder,'assumptions.txt'));
end
