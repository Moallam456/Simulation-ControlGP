function plotWorkspaceRobustness(folder,fixtures,rows)
%PLOTWORKSPACEROBUSTNESS Show coverage and the conditioning/error relationship.
f=figure('Visible','off','Color','w','Position',[50 50 1050 540]);
cleanup=onCleanup(@() close(f));
layout=tiledlayout(f,1,2);
ax=nexttile(layout);
hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); view(ax,3);
palette=lines(4);
kinds=["line","arc","circle","multi"];
for k=1:4
    idx=find(rows.Trajectory==kinds(k) & rows.Expected=="candidate");
    requests={fixtures(idx).request};
    points=cellfun(@(x) x.points_m,requests,'UniformOutput',false);
    cloud=vertcat(points{:});
    scatter3(ax,cloud(:,1),cloud(:,2),cloud(:,3),42,palette(k,:),'filled','DisplayName',kinds(k));
end
xlabel(ax,'Base X [m]'); ylabel(ax,'Base Y [m]'); zlabel(ax,'Base Z [m]');
title(ax,'Candidate taught TCP points'); legend(ax,'Location','best');
ax=nexttile(layout);
hold(ax,'on'); grid(ax,'on'); set(ax,'XScale','log','YScale','log');
for k=1:4
    idx=rows.Trajectory==kinds(k) & rows.Status=="REFERENCE_GENERATED" & ...
        rows.MaxConditionScaled>0 & isfinite(rows.MaxConditionScaled) & rows.TrueTimeMax_mm>0;
    scatter(ax,rows.MaxConditionScaled(idx),rows.TrueTimeMax_mm(idx),44,palette(k,:),'filled','DisplayName',kinds(k));
end
xlabel(ax,'Worst scaled Jacobian condition number'); ylabel(ax,'Max true-time TCP error [mm]');
title(ax,'Generated references'); legend(ax,'Location','best');
exportgraphics(f,fullfile(folder,'workspace-and-conditioning.png'),'Resolution',145);
end
