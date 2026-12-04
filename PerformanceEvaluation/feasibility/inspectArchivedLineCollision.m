function [samples,pairs,regions] = inspectArchivedLineCollision(robot,plan,playback,folder)
%INSPECTARCHIVEDLINECOLLISION Check all archived knots and all archived 2 ms ticks.
knots = analyzeCollisions(robot,plan.q);
ticks = analyzeCollisions(robot,playback.q);
samples = [sampleTable("PlanningKnot",plan.t,knots,robot); ...
    sampleTable("CommandTick",playback.t,ticks,robot)];
pairs = [pairTable("PlanningKnot",knots);pairTable("CommandTick",ticks)];
regions = [regionTable(samples(samples.Grid=="PlanningKnot",:)); ...
    regionTable(samples(samples.Grid=="CommandTick",:))];
writetable(samples,fullfile(folder,'collision-samples.csv'));
save(fullfile(folder,'collision-detail.mat'),'knots','ticks','samples','pairs','regions');
end

function rows = sampleTable(grid,t,report,robot)
n = numel(t);
tcp = char(robot.structure.frames.endEffector);
p = zeros(n,3);
for k = 1:n
    pose = getTransform(robot.model,report.q(k,:),tcp);
    p(k,:) = pose(1:3,4).';
end
rows = table(repmat(grid,n,1),t(:),report.isSelfColliding,report.minimumClearance, ...
    report.closestBodyPair(:,1),report.closestBodyPair(:,2),p(:,1),p(:,2),p(:,3), ...
    'VariableNames',{'Grid','Time_s','Collides','Clearance_m','BodyA','BodyB','TCPx_m','TCPy_m','TCPz_m'});
end

function rows = pairTable(grid,report)
[i,j,count] = find(report.collisionPairCounts);
rows = table(repmat(grid,numel(count),1),reshape(report.bodyNames(i),[],1), ...
    reshape(report.bodyNames(j),[],1),count,repmat(report.geometry.source,numel(count),1), ...
    repmat(report.geometry.status,numel(count),1), ...
    'VariableNames',{'Grid','BodyA','BodyB','CollidingSamples','GeometrySource','GeometryStatus'});
end

function rows = regionTable(samples)
edges = diff([false;samples.Collides;false]);
first = find(edges==1);
last = find(edges==-1)-1;
t = samples.Time_s;
pre = nan(size(first));
post = nan(size(last));
hasPre = first>1;
hasPost = last<height(samples);
pre(hasPre) = t(first(hasPre)-1);
post(hasPost) = t(last(hasPost)+1);
p = samples{:,{'TCPx_m','TCPy_m','TCPz_m'}};
rows = table(samples.Grid(first),t(first),t(last),pre,post,last-first+1,first==1, ...
    last==height(samples),p(first,:),p(last,:),vecnorm(p(first,:)-p(1,:),2,2), ...
    vecnorm(p(last,:)-p(1,:),2,2), ...
    'VariableNames',{'Grid','FirstColliding_s','LastColliding_s','PreviousClearSample_s', ...
    'NextClearSample_s','CollidingSamples','InitialCollides','TerminalCollides', ...
    'FirstTCP_m','LastTCP_m','FirstDistanceFromStart_m','LastDistanceFromStart_m'});
end
