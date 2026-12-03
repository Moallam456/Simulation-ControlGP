function export(r,d,folder)
assert(~isfolder(folder),'Choose a new experiment folder to avoid overwriting evidence'); mkdir(folder);
writetable(r.summary,fullfile(folder,'summary.csv'));
if ~isempty(r.joints), writetable(r.joints,fullfile(folder,'joints.csv')); end
save(fullfile(folder,'data.mat'),'r','d');
f=figure('Visible','off','Color','w'); cleanup=onCleanup(@()close(f));
plot3(r.pDesired(:,1)*1000,r.pDesired(:,2)*1000,r.pDesired(:,3)*1000,'--',r.pActual(:,1)*1000,r.pActual(:,2)*1000,r.pActual(:,3)*1000,'-'); axis equal; grid on; xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]'); legend('Desired','Actual'); title(r.source+" | "+r.status); exportgraphics(f,fullfile(folder,'path.png')); clf(f);
plot(r.t,r.tracking_mm,r.t,r.geometry_mm); grid on; xlabel('Time [s]'); ylabel('Error [mm]'); legend('Tracking','Geometric'); exportgraphics(f,fullfile(folder,'errors.png')); clf(f);
if isfield(r,'speedActual'), plot(r.t,r.speedDesired,'--',r.t,r.speedActual); grid on; xlabel('Time [s]'); ylabel('Speed [mm/s]'); legend('Desired','Actual'); exportgraphics(f,fullfile(folder,'speed.png')); clf(f); end
if isfield(r,'orientation_deg'), plot(r.t,r.orientation_deg); grid on; xlabel('Time [s]'); ylabel('Orientation error [deg]'); exportgraphics(f,fullfile(folder,'orientation.png')); end
end
