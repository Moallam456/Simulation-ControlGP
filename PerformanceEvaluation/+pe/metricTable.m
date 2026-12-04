function out=metricTable(r)
%METRICTABLE Compact unit-aware metrics with explicit availability.
out=table('Size',[0 7],'VariableTypes',{'string','string','string','string','double','string','string'}, ...
    'VariableNames',{'Group','Metric','Component','Unit','Value','Status','Reason'});
if isfield(r,'trialCount')
    read("A","ATp","mm",r.path,'ATp_mm');
    read("A","RTp","mm",r.path,'RTp_mm');
    pathAngular=struct();
    if isfield(r.path,'angularStatus')
        pathAngular=struct('status',r.path.angularStatus,'reason',r.path.angularReason);
        for name=["AngularAT_deg","AngularRT_deg"]
            if isfield(r.path,name), pathAngular.(name)=r.path.(name); end
        end
    end
    read("A","Angular AT","deg",pathAngular,'AngularAT_deg',["roll","pitch","yaw"]);
    read("A","Angular RT (3 sample SD)","deg",pathAngular,'AngularRT_deg',["roll","pitch","yaw"]);
    read("A","Repeat path overall SO3 max","deg",r.path,'SO3Max_deg');
    read("B","APp","mm",r.pose,'APp_mm');
    read("B","RPp","mm",r.pose,'RPp_mm');
    read("B","Signed AP","mm",r.pose,'signedAPxyz_mm',["X","Y","Z"]);
    angular=child(r.pose,'angular');
    if isfield(angular,'componentStatus'), angular.status=angular.componentStatus; end
    read("B","Angular AP","deg",angular,'mean_deg',["roll","pitch","yaw"]);
    read("B","Angular RP (3 sample SD)","deg",angular,'threeSampleStd_deg',["roll","pitch","yaw"]);
    if isfield(angular,'SO3_deg'), angular.SO3Maximum=max(angular.SO3_deg); end
    read("B","Settled overall SO3 max","deg",angular,'SO3Maximum');
    read("C","AV","%",r.velocity,'AV_pct');
    read("C","RV","%",r.velocity,'RV_pct');
    read("C","FV","mm/s",r.velocity,'FV_mm_s');
    read("D","Mean stabilization","s",r.stabilization,'mean_s');
    read("D","Worst overshoot","mm",r.stabilization,'worstOvershoot_mm');
    read("E","CR","mm",r.corners,'CR_mm');
    read("E","CO","mm",r.corners,'CO_mm');
    read("E","Constant orientation ATp","mm",r.reorientation,'ConstantATp_mm');
    read("E","Changing orientation ATp","mm",r.reorientation,'ChangingATp_mm');
    read("E","Reorientation difference","mm",r.reorientation,'DeltaATp_mm');
    return
end
stat("A","Finite seam distance","mm",r.path);
stat("A","Cartesian tracking norm","mm",child(r.path,'trackingNorm'));
stat("A","Signed Cartesian tracking","mm",child(r.path,'trackingXYZ'),["X","Y","Z"]);
projected=struct();
if isfield(r.path,'progressStatus')
    projected=struct('status',r.path.progressStatus,'reason',r.path.progressReason);
    for name=["coverage_pct","backwardTravel_mm","isOrdered"]
        if isfield(r.path,name), projected.(name)=r.path.(name); end
    end
end
read("A","Path span coverage","%",projected,'coverage_pct');
read("A","Backward projected travel","mm",projected,'backwardTravel_mm');
read("A","Ordered progression","1",projected,'isOrdered');
stat("A","SO3 orientation tracking","deg",r.rotation);
stat("A","Signed angular tracking","deg",child(r.rotation,'components'),["roll","pitch","yaw"]);
stat("C","Scalar velocity tracking","mm/s",r.velocity);
stat("C","Vector velocity tracking","mm/s",child(r.velocity,'vector'),["X","Y","Z"]);
stat("C","Signed seam speed","mm/s",child(r.path,'seamVelocity'));
read("C","Trial cruise AV","%",r.cruise,'AV_pct');
read("C","Trial cruise FV","mm/s",r.cruise,'FV_mm_s');
read("B","Settled attained position","m",r.pose,'attainedPosition_m',["X","Y","Z"]);
read("D","Stabilization","s",r.pose,'stabilization_s');
read("D","Overshoot","mm",r.pose,'overshoot_mm');
read("D","Settled endpoint error","mm",r.pose,'endpointError_mm');
read("D","Last observed endpoint error","mm",r.pose,'lastObservedError_mm');
read("D","Planned end to completion","s",r.pose,'plannedEndToCompletion_s');
read("D","Completion residual speed","mm/s",r.pose,'residualSpeed_mm_s');
read("E","Trial CR","mm",r.corner,'CR_mm');
read("E","Trial CO","mm",r.corner,'CO_mm');
read("E","Corner speed reduction","%",r.corner,'SpeedReduction_pct');
read("E","Speed at intended corner stop","mm/s",r.corner,'StopSpeed_mm_s');
stat("F","Seam deviations","mm",child(r.welding,'deviation'),["longitudinal","lateral","normal"]);
stat("F","Torch inclination","deg",child(r.welding,'inclination'),["transverse","longitudinal"]);
stat("F","Work and travel angle error","deg",child(r.welding,'angleError'),["work","travel"]);
stat("F","Contact-tip to workpiece distance","mm",child(r.welding,'ctwd'));
j=r.joints; axes="J"+(1:6);
position=child(j,'position');
for f=["mean","rms","maximum"]
    if isfield(position,f), position.(f)=rad2deg(position.(f)); end
end
stat("G","Joint controller-position tracking","deg",position,axes);
stat("G","Joint limited-velocity tracking","rad/s",child(j,'velocity'),axes);
stat("G","Actual joint acceleration","rad/s^2",child(j,'acceleration'),axes);
stat("G","Sampled joint jerk","rad/s^3",child(j,'sampledJerk'),axes);
stat("G","Velocity utilization","%",child(j,'velocityUtilization'),axes);
stat("G","Torque utilization","%",child(j,'torqueUtilization'),axes);
read("G","Saturation duration","s",child(j,'saturation'),'duration_s',axes);
read("G","Saturation peak difference","rad/s",child(j,'saturation'),'peakDifference_rad_s',axes);
for domain=["mechanical","electrical"]
    v=child(j,domain);
    for f=["positive","negative","net"]
        axisName=axes;
        if isfield(v,f+"_J") && isscalar(v.(f+"_J")), axisName="boundary"; end
        read("G",domain+" "+f+" energy","J",v,f+"_J",axisName);
    end
    axisName=axes;
    if isfield(v,'peakPower_W') && isscalar(v.peakPower_W), axisName="boundary"; end
    read("G",domain+" peak power","W",v,'peakPower_W',axisName);
end
stat("G","Model-estimated required torque","N*m",child(j,'requiredTorqueModel'),axes);
read("G","Provisional position margin","rad",j,'positionLimitMargin_rad',axes);
read("G","Minimum scaled singular value","1",j,'minimumScaledSingularValue');
read("G","Maximum scaled condition number","1",j,'maximumScaledCondition');
h=child(j,'hermite');
if isfield(h,'intervalJerk_rad_s3'), h.peakJerk=max(abs(h.intervalJerk_rad_s3),[],1); end
if isfield(h,'accelerationJump_rad_s2') && ~isempty(h.accelerationJump_rad_s2)
    h.peakAccelJump=max(abs(h.accelerationJump_rad_s2),[],1);
end
read("G","Hermite interval peak jerk","rad/s^3",h,'peakJerk',axes);
read("G","Hermite maximum acceleration jump","rad/s^2",h,'peakAccelJump',axes);
read("G","Hermite continuous peak velocity","rad/s",h,'peakJointSpeed_rad_s',axes);
v=child(r,'plannerValidation');
read("G","Planner sampled poses checked","count",v,'collisionSamples');
read("G","Planner sampled self-collisions","count",v,'collidingSamples');
read("G","Planner continuous joint-limit margin","rad",v,'continuousPositionLimitMargin_rad');

    function stat(group,label,unit,x,components)
        if nargin<5, components="all"; end
        for key=["mean","rms","maximum"]
            read(group,label+" "+key,unit,x,key,components);
        end
    end

    function read(group,label,unit,x,key,components)
        if nargin<6, components="all"; end
        val=nan(numel(components),1);
        reason="Required input, evidence, or eligible interval unavailable";
        if isfield(x,'reason') && strlength(string(x.reason))>0, reason=string(x.reason); end
        if isfield(x,key) && numel(x.(key))==numel(components)
            val=double(x.(key)(:));
        end
        for k=1:numel(components)
            status="unavailable"; why=reason;
            if ~isnan(val(k)), status="available"; why=""; end
            out(end+1,:)={group,label,string(components(k)),unit,val(k),status,why};
        end
    end
end

function value=child(s,key)
if isfield(s,key), value=s.(key);
else
    value=struct();
    if isfield(s,'reason'), value.reason=s.reason; end
end
end
