function [AP,RP]=poseMetrics(target,actual)
assert(isequal(size(target),[1 3]) && size(actual,2)==3 && size(actual,1)>=2 && all(isfinite([target;actual]),'all'),'Invalid pose data');
c=mean(actual,1); AP=norm(c-target); l=vecnorm(actual-c,2,2); RP=mean(l)+3*std(l);
end
