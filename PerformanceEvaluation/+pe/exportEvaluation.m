function exportEvaluation(result,folder,data)
%EXPORTEVALUATION Save separate single-trial or campaign records and diagnostics.
if nargin<3, data=struct(); end
assert(~isfolder(folder),'pe:ExportExists','Choose a new report folder.');
mkdir(folder);
metrics=pe.metricTable(result);
writetable(metrics,fullfile(folder,'metrics.csv'));
writetable(metrics(metrics.Status=="unavailable",:),fullfile(folder,'metric-availability.csv'));
if isfield(data,'coverage'), writetable(data.coverage,fullfile(folder,'signal-coverage.csv')); end
if isfield(result,'execution')
    e=result.execution;
    if all(isfield(e,{'status','plannedEnd_s','completion_s','timeout_s','terminalEvidence'}))
        post=find(e.postCompletion|e.postTimeout,1,'last');
        last=NaN;
        if ~isempty(post), last=result.t(post); end
        events=table(e.status,e.plannedEnd_s,e.completion_s,e.timeout_s,last,e.terminalEvidence, ...
            'VariableNames',{'Outcome','PlannedEnd_s','Completion_s','Timeout_s','LastObservedPostTerminal_s','Evidence'});
        writetable(events,fullfile(folder,'execution-events.csv'));
    end
end
save(fullfile(folder,'evaluation.mat'),'result','data');
if isfield(result,'trialCount')
    if isfield(result.path,'stationAccuracy_mm')
        f=figure('Visible','off','Color','w');
        closeFigure=onCleanup(@() close(f));
        plot(result.path.stations_m,result.path.stationAccuracy_mm,'-o', ...
            result.path.stations_m,result.path.stationRepeatability_mm,'-s');
        xlabel('Seam station (m)'); ylabel('Position error (mm)'); grid on;
        legend('Accuracy','Repeatability','Location','best');
        exportgraphics(f,fullfile(folder,'campaign-path.png'));
    end
    return
end
if ~isfield(data,'pActual'), return; end
f=figure('Visible','off','Color','w','Position',[50 50 840 620]);
closeFigure=onCleanup(@() close(f));
tiledlayout(f,2,1,'TileSpacing','compact');
nexttile;
plot3(data.pActual(:,1)*1000,data.pActual(:,2)*1000,data.pActual(:,3)*1000,'-');
hold on;
if isfield(data,'pDesired')
    plot3(data.pDesired(:,1)*1000,data.pDesired(:,2)*1000,data.pDesired(:,3)*1000,'--');
    legend('Actual TCP','Ideal reference','Location','best');
end
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)'); grid on; axis equal;
nexttile;
if isfield(result.path,'seam_mm')
    plot(result.t,result.path.seam_mm);
    ylabel('Finite seam distance (mm)');
else
    plot(result.t,result.execution.executing);
    ylabel('Execution eligibility');
end
xlabel('Simulation time (s)'); grid on;
exportgraphics(f,fullfile(folder,'trial-path.png'));
end
