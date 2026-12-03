function comparison = compareExactCircularGeometry(baselineFolder,exactFolder,outputFolder)
%COMPAREEXACTCIRCULARGEOMETRY Compare the frozen and exact R2025b exports.
% Input directories contain the line, arc, circle and multi run subfolders.
if ~isfolder(outputFolder), mkdir(outputFolder); end
kinds = ["line","arc","circle","multi"];
control = table(kinds([1 4]).',zeros(2,1),zeros(2,1),zeros(2,1),zeros(2,1), ...
    'VariableNames',{'Trajectory','MaxTimeDelta_s','MaxDesiredPositionDelta_m', ...
    'MaxJointDelta_rad','MaxJointDerivativeDelta'});
metrics = ["DesiredSeamOffsetMax_mm","TrackingRMS_mm","TrackingMax_mm","GeometryRMS_mm", ...
    "GeometryMax_mm","OrientationMax_deg","SpeedRMS_mm_s","SpeedMaxError_mm_s", ...
    "WeldMeanSpeed_mm_s","PeakSpeed_rad_s","PeakAcceleration_rad_s2", ...
    "PeakEstimatedJerk_rad_s3","CommandGridGeometryMax_mm","PlanningSeconds", ...
    "Duration_s","PathLength_m","Samples","IKSuccess_pct"];
comparison = table();
fig = figure('Visible','off','Color','w','Position',[100 100 1050 750]);
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig,2,2);

for k = 1:numel(kinds)
    kind = kinds(k);
    before = loadRun(baselineFolder,kind);
    after = loadRun(exactFolder,kind);
    assert(isequal(before.plan.startJoints,after.plan.startJoints) && ...
        isequal(before.properties.params,after.properties.params) && ...
        isequal(before.properties.structure,after.properties.structure), ...
        'Initial joints or robot configuration changed.');
    oldSettings = before.plan.settings;
    newSettings = after.plan.settings;
    if isfield(newSettings,'GeometryMethod'), newSettings = rmfield(newSettings,'GeometryMethod'); end
    assert(isequal(oldSettings,newSettings),'Controlled settings changed.');
    if kind=="line" || kind=="multi"
        ix = 1+(kind=="multi");
        control{ix,2:5} = [max(abs(before.plan.t-after.plan.t)), ...
            max(abs(before.plan.pDesired-after.plan.pDesired),[],'all'), ...
            max(abs(before.plan.q-after.plan.q),[],'all'), ...
            max([max(abs(before.d.qdActual-after.d.qdActual),[],'all'), ...
            max(abs(before.d.qddActual-after.d.qddActual),[],'all'), ...
            max(abs(before.jerk-after.jerk),[],'all')])];
        assert(all(control{ix,2:5}<=1e-12) && ...
            max(abs(before.d.RDesired-after.d.RDesired),[],'all')<=1e-12 && ...
            max(abs(before.d.pActual-after.d.pActual),[],'all')<=1e-12 && ...
            isequal(before.plan.ikAccepted,after.plan.ikAccepted), ...
            'An unchanged control trajectory regressed.');
        continue
    end

    assert(isequal(before.plan.arc,after.plan.arc) && ...
        isequal(before.plan.rawGeometry,after.plan.rawGeometry), ...
        'The taught circle or visualization waypoint fixture changed.');
    allRotations = cat(3,before.d.RDesired,after.d.RDesired);
    assert(max(abs(allRotations-after.d.RDesired(:,:,1)),[],'all')<=1e-12, ...
        'The frozen and exact fixtures differ in orientation over normalized progress.');
    oldGrid = loadGrid(baselineFolder,kind);
    newGrid = loadGrid(exactFolder,kind);
    oldValues = values(before,oldGrid,metrics);
    newValues = values(after,newGrid,metrics);
    delta = newValues-oldValues;
    improvement = nan(size(delta));
    errorMetric = ismember(metrics,["DesiredSeamOffsetMax_mm","TrackingRMS_mm", ...
        "TrackingMax_mm","GeometryRMS_mm","GeometryMax_mm","OrientationMax_deg", ...
        "SpeedRMS_mm_s","SpeedMaxError_mm_s","CommandGridGeometryMax_mm"]).';
    validDenominator = errorMetric & abs(oldValues)>1e-9;
    improvement(validDenominator) = -100*delta(validDenominator)./abs(oldValues(validDenominator));
    rows = table(repmat(kind,numel(metrics),1),metrics.',oldValues,newValues,delta,improvement, ...
        'VariableNames',{'Trajectory','Metric','Sampled','Exact','ExactMinusSampled','ErrorReduction_pct'});
    comparison = [comparison; rows]; %#ok<AGROW>
    ax = nexttile(layout,(k-2)*2+1);
    plot(ax,before.plan.t,before.r.desiredSeamOffset_mm,'--', ...
        after.plan.t,after.r.desiredSeamOffset_mm,'-', ...
        before.plan.t,before.r.geometry_mm,':',after.plan.t,after.r.geometry_mm,'-.');
    title(ax,kind+" · planning grid"); grid(ax,'on');
    ylabel(ax,'True seam distance [mm]'); xlabel(ax,'Time [s]');
    legend(ax,'Sampled desired','Exact desired','Sampled FK','Exact FK','Location','best');
    ax = nexttile(layout,(k-2)*2+2);
    plot(ax,oldGrid.t,oldGrid.r.geometry_mm,'--',newGrid.t,newGrid.r.geometry_mm,'-');
    title(ax,kind+" · 2 ms linear joint interpolation"); grid(ax,'on');
    ylabel(ax,'True seam distance [mm]'); xlabel(ax,'Time [s]');
    legend(ax,'Sampled geometry','Exact geometry','Location','best');
end
writetable(comparison,fullfile(outputFolder,'comparison.csv'));
writetable(control,fullfile(outputFolder,'unchanged-controls.csv'));
exportgraphics(fig,fullfile(outputFolder,'geometry-comparison.png'),'Resolution',150);
end

function data = loadRun(folder,kind)
data = load(fullfile(folder,kind,'data.mat'),'plan','d','r','jerk','properties');
end

function data = loadGrid(folder,kind)
data = load(fullfile(folder,kind,'interpolation','data.mat'),'r','t');
end

function x = values(run,grid,metrics)
x = zeros(numel(metrics),1);
for ii = 1:numel(metrics)
    name = metrics(ii);
    switch name
        case {"PeakSpeed_rad_s","PeakAcceleration_rad_s2","PeakEstimatedJerk_rad_s3"}
            x(ii) = max(run.r.joints.(name));
        case "CommandGridGeometryMax_mm"
            x(ii) = grid.r.summary.GeometryMax_mm;
        case "PathLength_m"
            x(ii) = run.plan.profiles.length;
        case "IKSuccess_pct"
            x(ii) = 100*mean(run.plan.ikAccepted);
        otherwise
            x(ii) = run.r.summary.(name);
    end
end
end
