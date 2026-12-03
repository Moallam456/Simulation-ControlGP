function runOvershootStudy(folder,archive)
%RUNOVERSHOOTSTUDY Locate Hermite extrema and diagnose selected events.
events=table(); reversed=table();
for kind=["line","arc","circle","multi"]
    for ms=[50 20 10 5 2]
        sub=fullfile(kind,ms+"ms");
        base=load(fullfile(archive.linear,sub,'data.mat'),'plan','d');
        cmd=load(fullfile(archive.cubic,sub,'command-data.mat'),'kernel','r','d','jerk','stopsTable');
        k=cmd.kernel; t=k.t;
        [b,detail]=hermiteIntervalBounds(k);
        [ref,~]=candidateReferenceMetrics(cmd.d,base.plan);
        [~,~,a0]=evaluateHermiteJointCommands(k,t(1:end-1),(1:numel(t)-1).');
        [~,~,a1]=evaluateHermiteJointCommands(k,t(2:end),(1:numel(t)-1).');
        jump=abs([a0(1,:);a0(2:end,:)-a1(1:end-1,:);a1(end,:)]);
        [~,jumpIndex]=max(jump,[],'all','linear');
        [node,jumpJoint]=ind2sub(size(jump),jumpIndex);
        [~,jerkIndex]=max(abs(cmd.jerk),[],'all','linear');
        [tick,jerkJoint]=ind2sub(size(cmd.jerk),jerkIndex);
        jerkTime=(cmd.r.t(tick)+cmd.r.t(tick+1))/2;
        jerkInterval=discretize(min(jerkTime,t(end)),t);
        [~,jOpp]=max(detail.oppositeVelocity,[],'all','linear');
        [oi,oj]=ind2sub(size(detail.oppositeVelocity),jOpp);
        [~,posIndex]=max(detail.overshoot,[],'all','linear');
        [pi,pj]=ind2sub(size(detail.overshoot),posIndex);
        [ii,jj]=find(detail.reversal);
        distance=min(abs(detail.oppositeTime(detail.reversal)-cmd.stopsTable.StopTime_s.'),[],2);
        [~,closest]=min(distance);
        context=struct('kind',kind,'ms',ms,'base',base,'cmd',cmd,'k',k,'ref',ref, ...
            'bounds',b,'detail',detail,'jump',jump);
        entries=[event(context,"position_overshoot",pi,pj,detail.overshootTime(pi,pj),detail.overshoot(pi,pj)); ...
            event(context,"opposite_velocity",oi,oj,detail.oppositeTime(oi,oj),detail.oppositeVelocity(oi,oj)); ...
            event(context,"acceleration_jump",min(node,numel(t)-1),jumpJoint,t(node),jump(node,jumpJoint)); ...
            event(context,"estimated_jerk",jerkInterval,jerkJoint,jerkTime,abs(cmd.jerk(tick,jerkJoint)))];
        if ~isempty(closest)
            vi=ii(closest); vj=jj(closest);
            entries=[entries;event(context,"reversal_near_stop",vi,vj,detail.oppositeTime(vi,vj),distance(closest))]; %#ok<AGROW>
        end
        events=[events;entries]; %#ok<AGROW>
        for n=1:numel(ii)
            reversed=[reversed;event(context,"reversal",ii(n),jj(n), ...
                detail.oppositeTime(ii(n),jj(n)),detail.oppositeVelocity(ii(n),jj(n)))]; %#ok<AGROW>
        end
    end
end
writetable(events,fullfile(folder,'events.csv'));
writetable(reversed,fullfile(folder,'reversals.csv'));

% Sample direct IK at three representative intervals. These points are only
% for diagnosing the interpolation and are kept out of all archived plans.
top=[];
for label=["position_overshoot","opposite_velocity","reversal_near_stop"]
    ix=find(events.Event==label);
    if label=="reversal_near_stop"
        % Prefer the strongest opposing velocity within two 50 ms knots of a stop.
        near=ix(events.StopDistance_s(ix)<=.10);
        if isempty(near), near=ix; end
        [~,i]=max(events.OppositeVelocity_rad_s(near));
        ix=near;
    else
        [~,i]=max(events.EventMagnitude(ix));
    end
    top(end+1)=ix(i); %#ok<AGROW>
end
selected=events(top,:);
[~,keys]=unique(selected(:,{'Trajectory','Planning_ms','Interval','Joint'}),'stable');
selection=events(top(keys),:);
writetable(selection,fullfile(folder,'diagnostic-selection.csv'));
[~,~,solve]=loadTrajectoryRobot();
summary=table(); samples=table();
f=figure('Visible','off','Color','w','Position',[100 100 1120 310*height(selection)]);
cleanup=onCleanup(@() close(f));
layout=tiledlayout(f,height(selection),3);
for n=1:height(selection)
    e=selection(n,:);
    sub=fullfile(e.Trajectory,e.Planning_ms+"ms");
    base=load(fullfile(archive.linear,sub,'data.mat'),'plan');
    cmd=load(fullfile(archive.cubic,sub,'command-data.mat'),'kernel');
    kernel=cmd.kernel;
    j=e.Joint;
    t=unique([linspace(e.Start_s,e.End_s,17).';e.EventTime_s;e.OvershootTime_s]);
    t=t(t>=e.Start_s & t<=e.End_s);
    [p,R]=continuousCartesianReference(base.plan,t);
    qIK=nan(numel(t),1);
    seed=kernel.q(e.Interval,:).';
    for i=1:numel(t)
        target=eye(4); target(1:3,1:3)=R(:,:,i); target(1:3,4)=p(i,:).';
        [q,info]=solve(target,seed);
        if ~info.success, continue; end
        qIK(i)=q(j); seed=q;
    end
    [qc,v,a]=evaluateHermiteJointCommands(kernel,t,repmat(e.Interval,numel(t),1));
    ql=interp1(kernel.t,kernel.q(:,j),t);
    success=nnz(isfinite(qIK));
    ikStep=diff(qIK);
    opposed=sign(e.EndPosition_rad-e.StartPosition_rad)*ikStep;
    if success<numel(t)
        interpretation="IK probe incomplete";
    elseif any(opposed < -1e-9)
        interpretation="Direct IK also changes direction inside this interval";
    else
        interpretation="Direct IK did not resolve the polynomial reversal";
    end
    peak=max(abs(qc(:,j)-qIK),[],'omitnan');
    row=table(e.Event,e.Trajectory,e.Planning_ms,e.Joint,e.Interval,success,numel(t),peak,interpretation, ...
        'VariableNames',{'Event','Trajectory','Planning_ms','Joint','Interval','IKSucceeded','IKSamples','MaxCubicVsIK_rad','Interpretation'});
    summary=[summary;row]; %#ok<AGROW>
    samples=[samples;table(repmat(n,numel(t),1),t,ql,qc(:,j),qIK,v(:,j),a(:,j), ...
        'VariableNames',{'Probe','Time_s','Linear_rad','Cubic_rad','DiagnosticIK_rad','CubicVelocity_rad_s','CubicAcceleration_rad_s2'})]; %#ok<AGROW>
    relative=(t-e.Start_s)*1000;
    ax=nexttile(layout);
    plot(ax,relative,1e6*([ql qc(:,j) qIK]-e.StartPosition_rad),'-');
    hold(ax,'on'); plot(ax,[0 relative(end)],1e6*[0 e.EndPosition_rad-e.StartPosition_rad],'ko');
    stationary=[e.Stationary1_s;e.Stationary2_s];
    stationary=stationary(isfinite(stationary));
    if ~isempty(stationary)
        extremum=evaluateHermiteJointCommands(kernel,stationary,repmat(e.Interval,numel(stationary),1));
        plot(ax,1000*(stationary-e.Start_s),1e6*(extremum(:,j)-e.StartPosition_rad),'md');
    end
    xline(ax,1000*(e.EventTime_s-e.Start_s),':'); grid(ax,'on');
    title(ax,sprintf('%s %g ms, J%d',e.Trajectory,e.Planning_ms,j));
    ylabel(ax,'Position change [µrad]');
    if n==1, legend(ax,'Linear','Hermite','Diagnostic IK','Original knots','Location','best'); end
    ax=nexttile(layout);
    slope=(e.EndPosition_rad-e.StartPosition_rad)/(e.End_s-e.Start_s);
    plot(ax,relative,v(:,j)); yline(ax,slope,'--'); yline(ax,0,':');
    xline(ax,1000*(e.EventTime_s-e.Start_s),':'); ylabel(ax,'Velocity [rad/s]'); grid(ax,'on');
    ax=nexttile(layout);
    plot(ax,relative,a(:,j)); yline(ax,0,'--'); xline(ax,1000*(e.EventTime_s-e.Start_s),':');
    ylabel(ax,'Acceleration [rad/s²]'); xlabel(ax,'Time into interval [ms]'); grid(ax,'on');
end
writetable(summary,fullfile(folder,'diagnostic-ik.csv'));
writetable(samples,fullfile(folder,'diagnostic-ik-samples.csv'));
save(fullfile(folder,'raw-events.mat'),'events','reversed','summary','samples');
exportgraphics(f,fullfile(folder,'selected-joint-intervals.png'),'Resolution',140);
end

function row=event(c,label,i,j,time,magnitude)
t=c.k.t;
mask=c.ref.t>=t(i) & c.ref.t<=t(i+1);
count=nnz(mask);
if ~any(mask), [~,nearest]=min(abs(c.ref.t-time)); mask(nearest)=true; end
[distance,stop]=min(abs(c.cmd.stopsTable.StopTime_s-time));
stops=c.cmd.stopsTable.KnotIndex;
row=table(c.kind,c.ms,label,i,j,t(i),t(i+1),time,magnitude, ...
    c.k.q(i,j),c.k.q(i+1,j),c.base.d.qdActual(i,j),c.base.d.qdActual(i+1,j), ...
    c.k.velocities(i,j),c.k.velocities(i+1,j),c.bounds.lower(i,j),c.bounds.upper(i,j), ...
    t(i)+c.k.h(i)*c.detail.root1(i,j),t(i)+c.k.h(i)*c.detail.root2(i,j), ...
    c.detail.overshoot(i,j),c.detail.overshootTime(i,j),c.detail.oppositeVelocity(i,j), ...
    c.cmd.stopsTable.StopTime_s(stop),distance,ismember(i,stops),ismember(i+1,stops), ...
    t(i+1)-t(i)<c.ms/1000-1e-12,count,max(c.ref.geometry_mm(mask)), ...
    max(c.ref.tracking_mm(mask)),max(c.cmd.r.tracking_mm(mask)),'VariableNames', ...
    {'Trajectory','Planning_ms','Event','Interval','Joint','Start_s','End_s','EventTime_s','EventMagnitude', ...
    'StartPosition_rad','EndPosition_rad','GradientStart_rad_s','GradientEnd_rad_s','UsedStart_rad_s','UsedEnd_rad_s', ...
    'Minimum_rad','Maximum_rad','Stationary1_s','Stationary2_s','Overshoot_rad','OvershootTime_s', ...
    'OppositeVelocity_rad_s','NearestStop_s','StopDistance_s','StartIsStop','EndIsStop','ShortInterval', ...
    'GridSamples','SeamMax_mm','ContinuousTrackingMax_mm','SampledTrackingMax_mm'});
end
