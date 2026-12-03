function plotResolutionComparison(folder,rows,linearFolder,cubicFolder)
%PLOTRESOLUTIONCOMPARISON Plot a common comparison and representative traces.
kinds = ["line","arc","circle","multi"];
f = figure('Visible','off','Color','w','Position',[60 60 1050 780]);
cleanup = onCleanup(@() close(f));
layout = tiledlayout(f,2,2);
for k = 1:numel(kinds)
    ax = nexttile(layout);
    hold(ax,'on'); grid(ax,'on');
    for method = ["linear","cubic"]
        select = find(rows.Trajectory==kinds(k) & rows.Method==method & rows.Status=="PASS");
        [x,order] = sort(rows.PayloadForComparison_f32_B(select)/1024);
        y = rows.CommandSeamMax_mm(select(order));
        plot(ax,x,y,'-o','DisplayName',method);
    end
    set(ax,'XScale','log','YScale','log');
    title(ax,kinds(k)); xlabel(ax,'Float32 knot payload [KiB]'); ylabel(ax,'Max command seam error [mm]');
    if k==1, legend(ax,'Location','best'); end
end
exportgraphics(f,fullfile(folder,'accuracy-vs-memory.png'),'Resolution',150);

clf(f); layout = tiledlayout(f,2,2);
for k = 1:numel(kinds)
    ax = nexttile(layout);
    hold(ax,'on'); grid(ax,'on');
    for method = ["linear","cubic"]
        select = find(rows.Trajectory==kinds(k) & rows.Method==method & rows.Status=="PASS");
        [x,order] = sort(rows.Planning_ms(select));
        plot(ax,x,rows.CommandSeamMax_mm(select(order)),'-o','DisplayName',method);
    end
    title(ax,kinds(k)); xlabel(ax,'Planner period [ms]'); ylabel(ax,'Max command seam error [mm]');
    if k==1, legend(ax,'Location','best'); end
end
exportgraphics(f,fullfile(folder,'linear-vs-cubic-resolution.png'),'Resolution',150);

% At 50 ms show cruise/ramps and finite-difference versus analytic joint
% speed for one representative case per path.
clf(f); layout = tiledlayout(f,4,2);
traces = cell(1,numel(kinds));
for k = 1:numel(kinds)
    name = fullfile(kinds(k),'50ms','command-data.mat');
    a = readTrace(fullfile(linearFolder,name));
    b = readTrace(fullfile(cubicFolder,name));
    traces{k} = {a,b};
    left = nexttile(layout);
    right = nexttile(layout);
    if isempty(a) || isempty(b), continue; end
    plot(left,a.t,a.r.speedDesired,':',a.t,a.r.speedActual,'--',b.t,b.r.speedActual);
    ylabel(left,'TCP [mm/s]'); title(left,kinds(k)); grid(left,'on');
    [~,j] = max(max(abs(b.vAnalytic),[],1));
    plot(right,a.t,a.qd(:,j),'--',b.t,b.qd(:,j),b.t,b.vAnalytic(:,j),':');
    ylabel(right,"J"+j+" [rad/s]"); grid(right,'on');
    if k==1
        legend(left,'Reference','Linear','Cubic','Location','best');
        legend(right,'Linear FD','Cubic FD','Cubic analytical','Location','best');
    end
    if k==numel(kinds), xlabel(left,'Time [s]'); xlabel(right,'Time [s]'); end
end
exportgraphics(f,fullfile(folder,'speed-and-velocity.png'),'Resolution',140);

clf(f); layout = tiledlayout(f,4,3);
for k = 1:numel(kinds)
    pair = traces{k};
    a = pair{1}; b = pair{2};
    if isempty(a) || isempty(b)
        for j = 1:3, nexttile(layout); end
        continue
    end
    [~,j] = max(max(abs(b.qdd),[],1));
    fields = ["qd","qdd","jerk"];
    labels = ["Velocity [rad/s]","Acceleration [rad/s^2]","Jerk [rad/s^3]"];
    times = {a.t,a.t,(a.t(2:end)+a.t(1:end-1))/2};
    for c = 1:3
        ax = nexttile(layout);
        plot(ax,times{c},a.(fields(c))(:,j),'--',times{c},b.(fields(c))(:,j));
        ylabel(ax,labels(c)); grid(ax,'on');
        if c==1, title(ax,kinds(k)+" J"+j); end
        if k==1 && c==3, legend(ax,'Linear FD','Cubic FD','Location','best'); end
        if k==numel(kinds), xlabel(ax,'Time [s]'); end
    end
end
exportgraphics(f,fullfile(folder,'joint-derivatives.png'),'Resolution',140);
end

function data = readTrace(file)
data = [];
if isfile(file)
    data = load(file,'t','r','qd','qdd','jerk','vAnalytic');
end
end
