function runFloat32Study(folder,archive)
%RUNFLOAT32STUDY Quantize all preferred cases and score independent double FK.
[robot,~,~]=loadTrajectoryRobot();
limits=robot.params.joints.positionLimits;
tcp=char(robot.structure.frames.endEffector);
metrics=table(); differences=table(); audits=table();
for kind=["line","arc","circle","multi"]
    [base,cmd]=candidateArchiveCase(archive,kind);
    original=base.plan;
    stops=cmd.stopsTable.KnotIndex;
    [payload,singleKernel]=candidateHermiteKnots(original,base.d.qdActual,stops,'single');
    audit=auditCandidatePrecision(payload,singleKernel);
    audit.Trajectory=repmat(kind,height(audit),1);
    audits=[audits;audit]; %#ok<AGROW>
    [qS,vS,aS,jS,heldS,queryS]=candidatePrecomputedCommands(singleKernel,cmd.t);
    assert(all(cellfun(@(x) isa(x,'single'),{qS,vS,aS,jS,queryS})), ...
        'An evaluated command changed arithmetic class.');
    assert(all(isfinite([qS vS aS jS]),'all'),'Nonfinite single-precision command.');
    [qD,vD]=candidatePrecomputedCommands(cmd.kernel,cmd.t);
    assert(max(abs(qD-cmd.q),[],'all')<=1e-12,'Double benchmark differs from the archive.');
    assert(isequal(qS(end,:),payload.q(end,:)) && isequal(qD(end,:),original.q(end,:)), ...
        'Terminal command does not reproduce its stored position.');
    [atKnots,atVel]=evaluateHermiteJointCommands(singleKernel,payload.t);
    assert(isequal(atKnots,payload.q) && all(atVel(stops,:)==0,'all'),'Quantized knots or stops changed.');
    diffQ=double(qS)-qD;
    diffV=double(vS)-vD;
    ts=double(payload.t);
    short=diff(original.t)<.05-1e-12;
    relative=abs(diff(ts)-diff(original.t))./diff(original.t);
    intervalChange=nnz(discretize(double(queryS),ts)~=discretize(cmd.query,original.t));
    d=table(kind,max(abs(diffQ),[],'all'),sqrt(mean(diffQ.^2,'all')), ...
        max(abs(diffV),[],'all'),sqrt(mean(diffV.^2,'all')), ...
        max(abs(ts-original.t))*1e6,max(abs(double(single(cmd.t))-cmd.t))*1e6, ...
        min(diff(original.t))*1e3,max(relative)*100,nnz(short),intervalChange,nnz(heldS~=cmd.held), ...
        max(abs(double(payload.q(end,:))-original.q(end,:))), ...
        'VariableNames',{'Trajectory','PositionMax_rad','PositionRMS_rad','VelocityMax_rad_s','VelocityRMS_rad_s', ...
        'KnotTimeMax_us','ClockTimeMax_us','ShortestInterval_ms','IntervalDurationMaxRelative_pct', ...
        'ShortIntervals','QuantizedIntervalChanges','HoldMaskChanges','StoredEndpointMax_rad'});
    differences=[differences;d]; %#ok<AGROW>
    for precision=["double","single"]
        if precision=="double"
            kernel=cmd.kernel;
            actual=cmd.d;
        else
            kernel=singleKernel;
            q=double(qS);
            qd=zeros(size(q));
            for j=1:size(q,2), qd(:,j)=gradient(q(:,j),cmd.t); end
            actual=pe.fromReference(robot.model,cmd.t,q,cmd.d.pDesired,original.path,tcp,qd);
        end
        [r,err]=candidateReferenceMetrics(actual,original); %#ok<ASGLU>
        [bounds,stopResidual,jump]=precisionBounds(kernel,stops);
        margin=min(min(bounds.lower-limits(:,1).',limits(:,2).'-bounds.upper),[],'all');
        row=[table(kind,precision,stopResidual,jump,bounds.overshoot,bounds.reversalCount,margin, ...
            'VariableNames',{'Trajectory','Precision','StopResidual_rad_s','VelocityJump_rad_s', ...
            'Overshoot_rad','ReversalIntervals','ContinuousLimitMargin_rad'}),r.summary];
        metrics=[metrics;row]; %#ok<AGROW>
    end
    save(fullfile(folder,kind+"-raw.mat"),'qS','vS','aS','jS','qD','vD','diffQ','diffV','heldS','queryS','payload','relative');
    fprintf('%s float32 position delta %.6g rad, velocity delta %.6g rad/s.\n',kind,d.PositionMax_rad,d.VelocityMax_rad_s);
end
writetable(metrics,fullfile(folder,'float32-metrics.csv'));
writetable(differences,fullfile(folder,'float32-differences.csv'));
writetable(audits,fullfile(folder,'arithmetic-audit.csv'));
end

function [bounds,residual,jump]=precisionBounds(k,stops)
i=(1:numel(k.t)-1).';
[~,left]=evaluateHermiteJointCommands(k,k.t(1:end-1),i);
[~,right]=evaluateHermiteJointCommands(k,k.t(2:end),i);
jump=double(max(abs(left(2:end,:)-right(1:end-1,:)),[],'all'));
residual=double(max(abs([left(stops(stops<numel(k.t)),:);right(stops(stops>1)-1,:)]),[],'all'));
% Solve extrema in double on the stored, rounded coefficients as an
% independent limit check. This does not alter the single command outputs.
bounds=hermiteIntervalBounds(structfun(@double,k,'UniformOutput',false));
end
