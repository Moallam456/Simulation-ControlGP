function plotFeasibilityEvidence(folder)
%PLOTFEASIBILITYEVIDENCE Show rejection times and the sampled collision region.
cases = readtable(fullfile(folder,'case-results.csv'),'TextType','string');
attempts = readtable(fullfile(folder,'planning-attempts.csv'),'TextType','string');
s = readtable(fullfile(folder,'line-05','collision-samples.csv'),'TextType','string');
fig = figure('Visible','off','Color','white','Position',[100 100 900 675]);
closeFigure = onCleanup(@() close(fig));
tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
ax = nexttile;
hold(ax,'on');
ids = cases.Case(1:4);
for k = 1:numel(ids)
    plot(ax,cases.OriginalFailedTime_s(k),k,'x','Color',[.10 .10 .10], ...
        'MarkerSize',8,'LineWidth',1.6,'HandleVisibility','off');
end
h(1) = plot(ax,NaN,NaN,'kx','MarkerSize',8,'LineWidth',1.6);
markers = ["o","s"];
colors = [.13 .36 .66;.77 .26 .15];
for i = 1:2
    period = 10/i;
    rows = attempts(attempts.Period_ms==period,:);
    [~,k] = ismember(rows.Case,ids);
    h(i+1) = plot(ax,rows.FirstFailedTime_s,k+.13*(-1)^i,markers(i), ...
        'Color',colors(i,:),'MarkerSize',6,'LineStyle','none','LineWidth',1.3);
end
yticks(ax,1:numel(ids));
yticklabels(ax,ids);
ylim(ax,[.5 numel(ids)+.5]);
xlabel(ax,'First rejected knot time (s)');
title(ax,'First full-path IK rejections');
legend(ax,h,{'50 ms archive','10 ms trial','5 ms trial'},'Location','southeast');
grid(ax,'on');

ax = nexttile;
ticks = s.Grid=="CommandTick";
knots = ~ticks;
hold(ax,'on');
plot(ax,s.Time_s(ticks),1e3*s.Clearance_m(ticks),'Color',[.13 .36 .66],'LineWidth',1.4);
plot(ax,s.Time_s(knots),1e3*s.Clearance_m(knots),'.','Color',[.30 .30 .30],'MarkerSize',7);
plot(ax,s.Time_s(ticks & logical(s.Collides)),1e3*s.Clearance_m(ticks & logical(s.Collides)), ...
    '.','Color',[.77 .26 .15],'MarkerSize',10);
xlabel(ax,'Archived time (s)');
ylabel(ax,'Minimum mesh distance (mm)');
title(ax,'line-05 sampled self-collision');
legend(ax,{'2 ms commands','50 ms planning knots','Colliding commands'},'Location','best');
grid(ax,'on');
exportgraphics(fig,fullfile(folder,'feasibility-diagnostics.png'),'Resolution',150);
end
