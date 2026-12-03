function folder = compare_resolution_interpolation(linearFolder,cubicFolder,runID)
%COMPARE_RESOLUTION_INTERPOLATION Combine outcomes, including failed cases.
arguments
    linearFolder (1,1) string
    cubicFolder (1,1) string
    runID (1,1) string = ""
end
root = fileparts(mfilename('fullpath'));
oldPath = path;
cleanup = onCleanup(@() path(oldPath));
addpath(fullfile(root,'PerformanceEvaluation'),'-begin');
folder = experimentRunFolder(root,"Experiments_02_03_CombinedComparison",runID);
[~,linearRunID] = fileparts(linearFolder);
[~,cubicRunID] = fileparts(cubicFolder);
writeBaselineJson(fullfile(folder,'configuration.json'),struct('linearRunID',linearRunID, ...
    'cubicRunID',cubicRunID,'MATLAB',string(version),'commandPeriod_s',.002));
linear = readtable(fullfile(linearFolder,'comparison','summary.csv'),'TextType','string');
cubic = readtable(fullfile(cubicFolder,'comparison','summary.csv'),'TextType','string');
assert(isequal(linear(:,1:2),cubic(:,1:2)) && height(linear)==20, ...
    'Expected 20 matched trajectory/resolution pairs.');
rows = [linear;cubic];
writetable(rows,fullfile(folder,'combined.csv'));
writetable(resolutionMemoryTable(rows),fullfile(folder,'memory.csv'));
paired = linear(:,1:2);
paired.LinearStatus = linear.Status;
paired.CubicStatus = cubic.Status;
for field = ["CommandSeamMax_mm","CommandTrackingMax_mm","SpeedRMS_mm_s","JointSpeed_rad_s", ...
        "JointAcceleration_rad_s2","JointJerk_rad_s3","BatchMedian_ms","SingleMedian_us"]
    paired.("Linear_"+field) = linear.(field);
    paired.("Cubic_"+field) = cubic.(field);
    paired.("CubicMinusLinear_"+field) = cubic.(field)-linear.(field);
end
paired.CubicOvershoot_rad = cubic.Overshoot_rad;
paired.CubicReversalIntervals = cubic.ReversalIntervals;
writetable(paired,fullfile(folder,'paired.csv'));
writetable(paired,fullfile(cubicFolder,'comparison','paired.csv'));
% Methods use positions only for linear, or positions and endpoint velocities
% for cubic with coefficients calculated on interval entry.
rows.PayloadForComparison_f32_B = rows.KnotsQ_f32_B;
sel = rows.Method=="cubic";
rows.PayloadForComparison_f32_B(sel) = rows.KnotsQV_f32_B(sel);
rows.DominatedInSeamAndPayload = false(height(rows),1);
for k = 1:height(rows)
    if rows.Status(k)~="PASS", continue; end
    same = rows.Trajectory==rows.Trajectory(k) & rows.Status=="PASS";
    a = rows.CommandSeamMax_mm-rows.CommandSeamMax_mm(k);
    b = rows.PayloadForComparison_f32_B-rows.PayloadForComparison_f32_B(k);
    rows.DominatedInSeamAndPayload(k) = any(same & a<=0 & b<=0 & (a<0 | b<0));
end
writetable(rows(:,{'Trajectory','Planning_ms','Method','Status','CommandSeamMax_mm', ...
    'PayloadForComparison_f32_B','DominatedInSeamAndPayload'}),fullfile(folder,'frontier.csv'));
plotResolutionComparison(folder,rows,linearFolder,cubicFolder);
end
