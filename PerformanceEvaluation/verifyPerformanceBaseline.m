function statuses = verifyPerformanceBaseline(folder)
%VERIFYPERFORMANCEBASELINE Preserve reports even when an individual check fails.
testNames = ["Metric suite","Synthetic demonstration","Robot model","Analytical IK", ...
    "TCP propagation","S-curve profiles","Position trajectory integration","Export and baseline validation"];
steps = {@metricSuite,@() syntheticDemo(folder),@validate_robot_ver2,@validate_robot_ver2_ik, ...
    @tcpValidation,@verifySCurveProfiles,@() verifyRobotVer2TrajectoryIntegration(folder,true), ...
    @() verifyExports(folder)};
states = strings(numel(steps),1);
for k = 1:numel(steps)
    name = sprintf('%02d',k);
    try
        report = steps{k}();
        save(fullfile(folder,name+"_report.mat"),'report');
        if isstruct(report) && isfield(report,'pass')
            assert(report.pass,'Performance:Verification','%s reported a failure.',testNames(k));
        end
        states(k) = "PASS";
    catch failure
        states(k) = "FAIL";
        writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(folder,name+"_error.txt"));
        fprintf(2,'%s: %s\n',testNames(k),failure.message);
    end
end
statuses = table(testNames.',states,'VariableNames',{'Check','Status'});
writetable(statuses,fullfile(folder,'verification.csv'));
writeBaselineJson(fullfile(folder,'source.json'),positionSource());
disp(statuses);
assert(all(states=="PASS"),'Performance:Verification','See %s for verification results.',folder);
end

function report = metricSuite()
report = run_tests();
assert(numel(report)==9,'Performance:MetricSuiteCount','Expected the original nine tests.');
end

function report = syntheticDemo(folder)
report = run_demo(fullfile(folder,'synthetic'));
summary = report.summary;
assert(all(abs([summary.TrackingRMS_mm summary.TrackingMax_mm ...
    summary.GeometryRMS_mm summary.GeometryMax_mm]-2)<1e-10) && ...
    summary.SpeedRMS_mm_s<1e-10 && isfile(fullfile(folder,'synthetic','summary.csv')), ...
    'Synthetic known-answer or export check failed.');
end

function report = tcpValidation()
report = validate_robot_ver2_tcp();
report.pass = report.softwarePass && report.measurement.pass && ...
    report.measurement.zeroPoseCompositionError<1e-12;
end

function report = verifyExports(folder)
kinds = ["line","arc","circle","multi"];
settings = struct('Speed',.10,'Acceleration',.25,'Jerk',1.00,...
    'PlanningPeriod',.05,'ArcLengthSpacing',.005,'Animate',false);
status = strings(size(kinds));
required = ["summary.csv","joints.csv","data.mat","configuration.json","robot.json", ...
    "source.json","validation.csv","tcp.png","joint-trajectories.png"];
for k = 1:numel(kinds)
    destination = fullfile(folder,kinds(k));
    mkdir(destination);
    try
        status(k) = evaluatePositionBaseline(kinds(k),settings,destination,false);
        assert(all(isfile(fullfile(destination,required))),'Experiment export is incomplete.');
    catch failure
        status(k) = "ERROR";
        writelines(string(getReport(failure,'extended','hyperlinks','off')),fullfile(destination,'error.txt'));
    end
    writelines(status(k),fullfile(destination,'status.txt'));
end
report = struct('trajectories',table(kinds.',status.','VariableNames',{'Trajectory','Status'}), ...
    'pass',all(status=="PASS"));
writetable(report.trajectories,fullfile(folder,'trajectory-exports.csv'));
end
