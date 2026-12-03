function runContinuousReferenceStudy(folder,archive)
%RUNCONTINUOUSREFERENCESTUDY Re-evaluate the archived 40 cases without IK/FK.
metrics=table(); knots=table();
f=figure('Visible','off','Color','w','Position',[100 100 1000 670]);
cleanup=onCleanup(@() close(f));
layout=tiledlayout(f,2,2);
for kind=["line","arc","circle","multi"]
    ax=nexttile(layout);
    baseline=load(fullfile(archive.linear,kind,'50ms','data.mat'),'plan');
    for ms=[50 20 10 5 2]
        name=fullfile(kind,ms+"ms");
        data=load(fullfile(archive.linear,name,'data.mat'),'plan');
        plan=data.plan;
        [p,R,v]=continuousCartesianReference(plan,plan.t);
        [refP,refR,refV]=continuousCartesianReference(baseline.plan,plan.t);
        pd=max(abs(p-plan.pDesired),[],'all');
        rd=max(abs(R-plan.poseDesired(1:3,1:3,:)),[],'all');
        vd=max(abs(v-plan.vDesired),[],'all');
        independence=max([abs(p-refP);abs(v-refV)],[],'all');
        assert(max([pd rd vd independence max(abs(R-refR),[],'all')])<=1e-12, ...
            'Continuous reference mismatch (%s %g ms): position %.4g, rotation %.4g, velocity %.4g, clock %.4g, rotation clock %.4g.', ...
            kind,ms,pd,rd,vd,independence,max(abs(R-refR),[],'all'));
        boundaries=[plan.t(1),arrayfun(@(x) x.time(end),plan.profiles)];
        [stopP,~,stopV,~,stopA]=continuousCartesianReference(plan,boundaries);
        assert(max(abs(stopV),[],'all')<=1e-12 && max(abs(stopA))<=1e-12,'Waypoint stop conditions changed.');
        if isfield(plan,'waypoints')
            assert(max(abs(stopP-plan.waypoints),[],'all')<=1e-12,'Waypoint positions changed.');
        else
            assert(max(pe.pathDistance(p,plan.path))<=1e-12,'Circular reference left the true seam.');
        end
        knots=[knots;table(kind,ms,pd,rd,vd,independence,'VariableNames', ...
            {'Trajectory','Planning_ms','KnotPositionDelta_m','KnotRotationMatrixDelta','KnotVelocityDelta_m_s','ClockIndependenceDelta'})]; %#ok<AGROW>
        for method=["linear","cubic"]
            command=load(fullfile(archive.(method),name,'command-data.mat'),'d','r');
            [r,vectorError]=candidateReferenceMetrics(command.d,plan);
            previous=command.r;
            assert(max(abs(r.geometry_mm-previous.geometry_mm))<=1e-10,'Archived seam metrics changed.');
            record=[table(kind,ms,method,previous.summary.TrackingRMS_mm,previous.summary.TrackingMax_mm, ...
                'VariableNames',{'Trajectory','Planning_ms','Method','SampledTrackingRMS_mm','SampledTrackingMax_mm'}),r.summary];
            metrics=[metrics;record]; %#ok<AGROW>
            if ms==50
                plot(ax,r.t,r.tracking_mm,'DisplayName',method); hold(ax,'on');
                grid(ax,'on'); title(ax,kind); xlabel(ax,'Time [s]'); ylabel(ax,'True-time TCP error [mm]');
                legend(ax,'Location','best');
            end
            dest=fullfile(folder,name,method);
            mkdir(dest);
            save(fullfile(dest,'metrics.mat'),'r','vectorError');
        end
    end
    fprintf('Continuous reference verified for %s.\n',kind);
end
writetable(metrics,fullfile(folder,'continuous-metrics.csv'));
writetable(knots,fullfile(folder,'knot-verification.csv'));
exportgraphics(f,fullfile(folder,'continuous-tracking-50ms.png'),'Resolution',140);
end
