function compareCandidateValidation(folder,~)
%COMPARECANDIDATEVALIDATION Combine the four preferred cases from one run.
root=fileparts(folder);
a=readtable(fullfile(root,'continuous_reference','continuous-metrics.csv'),'TextType','string');
b=readtable(fullfile(root,'float32_validation','float32-differences.csv'),'TextType','string');
c=readtable(fullfile(root,'active_interval_evaluation','active-metrics.csv'),'TextType','string');
m=readtable(fullfile(root,'active_interval_evaluation','active-memory.csv'),'TextType','string');
events=readtable(fullfile(root,'overshoot_analysis','events.csv'),'TextType','string');
summary=table();
for kind=["line","arc","circle","multi"]
    old=a(a.Trajectory==kind & a.Planning_ms==50 & a.Method=="linear",:);
    cubic=a(a.Trajectory==kind & a.Planning_ms==50 & a.Method=="cubic",:);
    single=b(b.Trajectory==kind,:);
    active=c(c.Trajectory==kind & c.Precision=="single",:);
    mem=m(m.Trajectory==kind & m.Precision=="single",:);
    event=events(events.Trajectory==kind & events.Planning_ms==50 & events.Event=="position_overshoot",:);
    summary=[summary;table(kind,old.TrackingMax_mm,cubic.TrackingMax_mm,cubic.GeometryMax_mm, ...
        old.TrackingRMS_mm,cubic.TrackingRMS_mm,event.Overshoot_rad,single.PositionMax_rad, ...
        single.VelocityMax_rad_s,active.PositionMaxDelta_rad,mem.CompleteKnots_B,mem.ActiveCoefficients_B, ...
        mem.ActivePayloadExcludingScratch_B,mem.PrecomputedPayload_B,active.MedianFullActiveBatch_ms, ...
        'VariableNames',{'Trajectory','LinearTrueTimeMax_mm','CubicTrueTimeMax_mm','CubicSeamMax_mm', ...
        'LinearTrueTimeRMS_mm','CubicTrueTimeRMS_mm','CubicOvershoot_rad','Float32PositionDelta_rad', ...
        'Float32VelocityDelta_rad_s','Float32ActiveEquivalence_rad','Float32Knots_B','Float32ActiveCoefficients_B', ...
        'Float32ActivePayload_B','Float32PrecomputedPayload_B','Float32ActiveBatch_ms'})]; %#ok<AGROW>
end
writetable(summary,fullfile(folder,'preferred-configuration.csv'));
linear=a(a.Method=="linear",:); cubic=a(a.Method=="cubic",:);
assert(isequal(linear(:,1:2),cubic(:,1:2)) && height(linear)==20,'Expected 20 matched comparisons.');
pairs=linear(:,1:2);
for name=["SampledTrackingRMS_mm","SampledTrackingMax_mm","TrackingRMS_mm","TrackingMax_mm", ...
        "VectorVelocityRMS_mm_s","VectorVelocityMax_mm_s","OrientationMax_deg","WeldMeanSpeed_mm_s", ...
        "WeldSpeedStd_mm_s","GeometryRMS_mm","GeometryMax_mm"]
    pairs.("Linear_"+name)=linear.(name);
    pairs.("Cubic_"+name)=cubic.(name);
    pairs.("CubicMinusLinear_"+name)=cubic.(name)-linear.(name);
end
writetable(pairs,fullfile(folder,'corrected-pairs.csv'));
end
