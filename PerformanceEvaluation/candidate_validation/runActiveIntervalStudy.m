function runActiveIntervalStudy(folder,archive)
%RUNACTIVEINTERVALSTUDY Verify a monotonic cursor with a single coefficient block.
metrics=table(); memory=table();
for kind=["line","arc","circle","multi"]
    [base,cmd]=candidateArchiveCase(archive,kind);
    for precision=["double","single"]
        plan=base.plan;
        stops=cmd.stopsTable.KnotIndex;
        [knots,full]=candidateHermiteKnots(plan,base.d.qdActual,stops,char(precision));
        [q,v,a,j,trace]=evaluateActiveHermite(knots,cmd.t);
        [qf,vf,af,jf,held]=candidatePrecomputedCommands(full,cmd.t);
        delta=[max(abs(double(q)-double(qf)),[],'all'),max(abs(double(v)-double(vf)),[],'all'), ...
            max(abs(double(a)-double(af)),[],'all'),max(abs(double(j)-double(jf)),[],'all')];
        compareArrays({q,v,a,j},{qf,vf,af,jf},precision);
        assert(isequal(q(end,:),knots.q(end,:)) && all([v(held,:) a(held,:) j(held,:)]==0,'all'), ...
            'Active final hold differs from the archived convention.');
        [atKnots,atV]=evaluateActiveHermite(knots,knots.t);
        assert(isequal(atKnots,knots.q) && all(atV(stops,:)==0,'all'),'An active knot or stop changed.');
        clock=cast(cmd.t,'like',knots.t);
        expected=discretize(min(clock,knots.t(end)),knots.t);
        assert(isequal(trace.interval,expected) && all(diff(trace.interval)>=0) && ...
            all(trace.transitions==[trace.interval(1)-1;diff(trace.interval)]) && ...
            sum(trace.transitions)==numel(knots.t)-2,'Active cursor skipped a transition.');
        samples=benchmark(knots,full,cmd.t);
        values=[median(samples,1),max(samples,[],1)-min(samples,[],1)];
        timingNames={'Prepare_us','Position_us','AdvanceAndPrepare_us','FullActiveBatch_ms','FullPrecomputedBatch_ms'};
        writetable(array2table(samples,'VariableNames',timingNames),fullfile(folder,kind+"-"+precision+"-timings.csv"));
        row=[table(kind,precision,numel(knots.t),numel(cmd.t),delta(1),delta(2),delta(3),delta(4), ...
            sum(trace.transitions),max(trace.transitions),'VariableNames',{'Trajectory','Precision','Knots','Commands', ...
            'PositionMaxDelta_rad','VelocityMaxDelta_rad_s','AccelerationMaxDelta_rad_s2','JerkMaxDelta_rad_s3', ...
            'CursorTransitions','MaxTransitionsPerTick'}), ...
            array2table(values,'VariableNames',strcat([repmat({'Median'},1,5),repmat({'Range'},1,5)],[timingNames timingNames]))];
        metrics=[metrics;row]; %#ok<AGROW>
        memory=[memory;memoryRow(kind,precision,knots,full,stops)]; %#ok<AGROW>
        save(fullfile(folder,kind+"-"+precision+"-raw.mat"),'q','v','a','j','trace','delta','samples');
        fprintf('%s %s active agreement: q %.4g, v %.4g, a %.4g, j %.4g.\n',kind,precision,delta);
    end
end
writetable(metrics,fullfile(folder,'active-metrics.csv'));
writetable(memory,fullfile(folder,'active-memory.csv'));
end

function compareArrays(active,full,precision)
for i=1:4
    actual=active{i}; expected=full{i};
    assert(isa(actual,precision) && all(isfinite(actual),'all'),'Invalid active arithmetic output.');
    % Array-level roundoff bound in the working precision. Derivatives use
    % their respective numerical scales, especially on short intervals.
    scale=max(1,max(abs(double(expected)),[],'all'));
    assert(max(abs(double(actual)-double(expected)),[],'all')<=64*eps(precision)*scale, ...
        'Active polynomial differs from precomputation.');
end
end

function samples=benchmark(knots,full,t)
ix=round(linspace(1,numel(knots.t)-2,128));
warm=candidateActiveInterval(knots,ix(1));
candidateActivePolynomial(warm,knots.t(ix(1)));
advanceCandidateInterval(warm,knots,knots.t(ix(1)+1));
evaluateActiveHermite(knots,t);
candidatePrecomputedCommands(full,t);
samples=zeros(7,5);
for trial=1:size(samples,1)
    preparation=0; polynomial=0; transition=0;
    for i=ix
        clock=tic;
        state=candidateActiveInterval(knots,i);
        preparation=preparation+toc(clock);
        clock=tic;
        candidateActivePolynomial(state,knots.t(i));
        polynomial=polynomial+toc(clock);
        clock=tic;
        advanceCandidateInterval(state,knots,knots.t(i+1));
        transition=transition+toc(clock);
    end
    clock=tic;
    evaluateActiveHermite(knots,t);
    active=toc(clock);
    clock=tic;
    candidatePrecomputedCommands(full,t);
    precomputed=toc(clock);
    samples(trial,:)=[1e6*[preparation polynomial transition]/numel(ix),1e3*[active precomputed]];
end
end

function row=memoryRow(kind,precision,knots,full,stops)
t=knots.t; q=knots.q; v=knots.v;
state=candidateActiveInterval(knots,1);
block=state.coefficients; start=state.start; h=state.h; cursor=state.i;
allCoefficients=full.coefficients;
allDurations=full.h;
w=whos('t','q','v','block','start','h','cursor','allCoefficients','allDurations');
bytes=struct();
for i=1:numel(w), bytes.(w(i).name)=w(i).bytes; end
% Arithmetic scratch estimate: four joint vectors (delta, left, right and
% one accumulating Horner/coeff result) plus four scalar temporaries.
scalarBytes=bytes.h;
scratch=(4*size(q,2)+4)*scalarBytes;
stopBytes=4*numel(stops);
% Algorithmic payloads exclude MATLAB struct headers, outputs and buffers.
row=table(kind,precision,bytes.q+bytes.v,bytes.t,bytes.q+bytes.v+bytes.t,bytes.block, ...
    bytes.start+bytes.h,4,bytes.cursor,scratch,stopBytes,bytes.allCoefficients,bytes.allDurations, ...
    bytes.q+bytes.v+bytes.t+bytes.block+bytes.start+bytes.h+4+stopBytes, ...
    bytes.q+bytes.v+bytes.t+bytes.allCoefficients+bytes.allDurations+stopBytes, ...
    'VariableNames',{'Trajectory','Precision','PositionVelocityKnots_B','KnotTimestamps_B','CompleteKnots_B', ...
    'ActiveCoefficients_B','ActiveStartDuration_B','EstimatedCursor_B','MATLABCursor_B', ...
    'EstimatedArithmeticScratch_B','EstimatedStopIndices_B','PrecomputedCoefficients_B', ...
    'PrecomputedDurations_B','ActivePayloadExcludingScratch_B','PrecomputedPayload_B'});
end
