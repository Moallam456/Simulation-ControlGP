function r=evaluateCampaign(trials,options)
%EVALUATECAMPAIGN Aggregate independent valid repeated trials.
arguments
    trials (1,:) cell
    options (1,1) struct
end
r=struct('trialCount',numel(trials),'path',unavailable("Explicit geometry and normal stations required"), ...
    'pose',unavailable("Explicit commanded pose required"),'velocity',unavailable("All repetitions need comparable central-half cruise"), ...
    'stabilization',unavailable("All repetitions need valid tails and settled positions"), ...
    'corners',unavailable("All repetitions need the same valid local corner test"), ...
    'reorientation',unavailable("Explicit constant/changing orientation repetition labels required"));
if numel(trials)<2, return; end
results=[trials{:}];
if all(isfield(options,{'path','stations_m'}))
    frames=[];
    if isfield(options,'stationRotations'), frames=options.stationRotations; end
    r.path=pe.pathRepeatability(options.path,options.stations_m,[results.pathRun],frames);
    if isfield(options,'orientationLabels')
        labels=string(options.orientationLabels);
        first=labels=="constant"; second=labels=="changing";
        if numel(labels)==numel(trials) && nnz(first)>=2 && nnz(second)>=2
            runs=[results.pathRun];
            a=pe.pathRepeatability(options.path,options.stations_m,runs(first));
            b=pe.pathRepeatability(options.path,options.stations_m,runs(second));
            if a.status=="available" && b.status=="available"
                r.reorientation=struct('status',"available",'reason',"",'ConstantATp_mm',a.ATp_mm, ...
                    'ChangingATp_mm',b.ATp_mm,'DeltaATp_mm',b.ATp_mm-a.ATp_mm);
            end
        end
    end
end
pose={results.pose};
valid=cellfun(@(x)x.status=="available",pose);
if all(valid)
    r.stabilization=struct('status',"available",'reason',"", ...
        'mean_s',mean(cellfun(@(x)x.stabilization_s,pose)),'worstOvershoot_mm',max(cellfun(@(x)x.overshoot_mm,pose)));
    if isfield(options,'commandedPosition_m')
        positions=cell2mat(cellfun(@(x)x.attainedPosition_m,pose(:),'UniformOutput',false));
        p=options.commandedPosition_m;
        if isfield(options,'commandedRotation') && all(cellfun(@(x)isfield(x,'attainedRotation'),pose))
            attained=cellfun(@(x)x.attainedRotation,pose,'UniformOutput',false);
            r.pose=pe.poseRepeatability(p,positions,options.commandedRotation,cat(3,attained{:}));
        else
            r.pose=pe.poseRepeatability(p,positions);
        end
    end
end
runs={results.cruise};
if all(cellfun(@(x)x.status=="available",runs))
    means=cellfun(@(x)x.mean_m_s,runs);
    command=cellfun(@(x)x.command_m_s,runs);
    if all(command==command(1))
        r.velocity=struct('status',"available",'reason',"",'AV_pct',100*(mean(means)-command(1))/command(1), ...
            'RV_pct',300*std(means,0)/command(1),'FV_mm_s',max(cellfun(@(x)x.FV_mm_s,runs)));
    end
end
corners={results.corner};
if all(cellfun(@(x)x.status=="available",corners))
    mode=string(cellfun(@(x)x.testMode,corners,'UniformOutput',false));
    if all(mode==mode(1))
        r.corners=struct('status',"available",'reason',"",'CR_mm',max(cellfun(@(x)x.CR_mm,corners)), ...
            'CO_mm',max(cellfun(@(x)x.CO_mm,corners)),'testMode',mode(1));
    end
end
end

function r=unavailable(reason)
r=struct('status',"unavailable",'reason',reason);
end
