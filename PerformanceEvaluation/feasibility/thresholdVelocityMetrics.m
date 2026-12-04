function [summary,interval] = thresholdVelocityMetrics(id,threshold,plan,qdMax,jointNames)
%THRESHOLDVELOCITYMETRICS Screen completed plans or diagnostic accepted prefixes.
n = nnz(plan.ikAccepted);
assert(n>=2 && all(plan.ikAccepted(1:n)),'Velocity screening requires a contiguous IK prefix.');
prefix = struct('t',plan.t(1:n),'q',plan.q(1:n,:));
slope = zeros(size(prefix.q));
for j = 1:size(slope,2)
    slope(:,j) = gradient(prefix.q(:,j),prefix.t);
end
stopTimes = [plan.t(1),arrayfun(@(profile) profile.time(end),plan.profiles)];
[isStop,stopIndices] = ismembertol(stopTimes,prefix.t,1e-12,'DataScale',1);
[~,kernel] = candidateHermiteKnots(prefix,slope,stopIndices(isStop),'single');
envelope = hermiteIntervalBounds(structfun(@double,kernel,'UniformOutput',false));
average = diff(prefix.q,1,1)./diff(prefix.t);
peak = envelope.peakJointSpeed;
percent = 100*peak./qdMax;
violating = strings(n-1,1);
for i = 1:n-1
    violating(i) = strjoin(jointNames(peak(i,:)>qdMax),"|");
end
interval = table(prefix.t(1:end-1),prefix.t(2:end),average,peak,percent,violating, ...
    'VariableNames',{'Start_s','End_s','AverageVelocity_rad_s','HermitePeakVelocity_rad_s', ...
    'PeakUtilization_pct','ViolatingJoints'});
complete = all(plan.ikAccepted);
summary = table(id,threshold,complete,n,prefix.t(end),max(abs(average),[],1),max(peak,[],1), ...
    max(percent,[],1),strjoin(jointNames(any(peak>qdMax,1)),"|"),nnz(violating~=""), ...
    'VariableNames',{'Case','Threshold_rad','CompleteIK','AcceptedKnots','LastAcceptedTime_s', ...
    'MaxAbsAverageVelocity_rad_s','MaxHermitePeakVelocity_rad_s','PeakUtilization_pct', ...
    'ViolatingJoints','ViolatingIntervals'});
end
