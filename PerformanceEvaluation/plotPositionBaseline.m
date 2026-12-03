function plotPositionBaseline(folder,kind,plan,d,r,jerkTime,jerk)
%PLOTPOSITIONBASELINE Export technical plots after numerical evaluation.
f = figure('Visible','off','Color','w','Position',[100 100 1040 820]);
cleanup = onCleanup(@() close(f));
layout = tiledlayout(f,2,2);
title(layout,kind+" | robot_ver2 reference",'Interpreter','none');
ax = nexttile(layout);
desired = d.pDesired*1000;
actual = d.pActual*1000;
plot3(ax,desired(:,1),desired(:,2),desired(:,3),'--',actual(:,1),actual(:,2),actual(:,3),'-');
axis(ax,'equal'); grid(ax,'on'); xlabel(ax,'X [mm]'); ylabel(ax,'Y [mm]'); zlabel(ax,'Z [mm]');
legend(ax,'Desired','FK at welding TCP','Location','best');

ax = nexttile(layout);
plot(ax,d.t,[r.geometry_mm,r.sampledGeometry_mm,r.tracking_mm]);
grid(ax,'on'); xlabel(ax,'Time [s]'); ylabel(ax,'Position error [mm]');
legend(ax,'Intended seam','Sampled path','Timed FK residual','Location','best');
ax = nexttile(layout);
plot(ax,d.t,r.orientation_deg);
grid(ax,'on'); xlabel(ax,'Time [s]'); ylabel(ax,'Orientation residual [deg]');
ylim(ax,[0 max(1e-6,1.15*max(r.orientation_deg))]);
ax = nexttile(layout);
plot(ax,d.t,[r.speedDesired,r.speedActual]); hold(ax,'on');
yline(ax,1000*plan.settings.Speed,':');
grid(ax,'on'); xlabel(ax,'Time [s]'); ylabel(ax,'TCP speed [mm/s]');
legend(ax,'Planned','Jacobian reconstruction','Requested cruise','Location','best');
exportgraphics(f,fullfile(folder,'tcp.png'),'Resolution',150);
clf(f);
layout = tiledlayout(f,2,2);
title(layout,kind+" | joint reference");
values = {plan.q,d.qdActual,d.qddActual,jerk};
labels = ["Position [rad]","Velocity [rad/s]","Acceleration [rad/s^2]","Estimated jerk [rad/s^3]"];
times = {d.t,d.t,d.t,jerkTime};
for k = 1:numel(values)
    ax = nexttile(layout);
    plot(ax,times{k},values{k});
    grid(ax,'on'); xlabel(ax,'Time [s]'); ylabel(ax,labels(k));
end
legend(ax,compose('J%d',1:size(plan.q,2)),'Location','best');
exportgraphics(f,fullfile(folder,'joint-trajectories.png'),'Resolution',150);
end
