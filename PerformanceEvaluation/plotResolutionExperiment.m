function plotResolutionExperiment(folder,rows)
%PLOTRESOLUTIONEXPERIMENT Plot accuracy, planner cost and minimal knot payload.
folder = fullfile(folder,'comparison');
f = figure('Visible','off','Color','w','Position',[60 60 1020 770]);
cleanup = onCleanup(@() close(f));
layout = tiledlayout(f,2,2);
data = {rows.CommandSeamMax_mm, rows.PlanningMedian_s, rows.KnotsQ_f32_B/1024, rows.CommandSeamMax_mm};
xdata = {rows.Planning_ms,rows.Planning_ms,rows.Planning_ms,rows.KnotsQ_f32_B/1024};
yl = ["Max commanded seam error [mm]","Median planning time [s]","Position knots [KiB]","Max commanded seam error [mm]"];
for tile = 1:4
    ax = nexttile(layout);
    hold(ax,'on'); grid(ax,'on');
    for kind = unique(rows.Trajectory,'stable').'
        sel = find(rows.Trajectory==kind & rows.Status=="PASS");
        [x,order] = sort(xdata{tile}(sel));
        plot(ax,x,data{tile}(sel(order)),'-o','DisplayName',kind);
    end
    xlabel(ax,'Planning period [ms]'); ylabel(ax,yl(tile));
    if tile==4, xlabel(ax,'Position knots [KiB]'); end
    if tile==1, legend(ax,'Location','best'); end
end
exportgraphics(f,fullfile(folder,'resolution-tradeoffs.png'),'Resolution',140);
end
