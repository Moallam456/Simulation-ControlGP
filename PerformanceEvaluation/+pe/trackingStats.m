function stats = trackingStats(t,error,valid)
%TRACKINGSTATS Time-weighted component statistics on complete valid intervals.
t=t(:);
if nargin<3, valid=all(isfinite(error),2); end
valid=valid(:)&all(isfinite(error),2);
assert(numel(t)==size(error,1) && all(isfinite(t)) && all(diff(t)>0),'pe:Time','Invalid time grid.');
use=valid(1:end-1)&valid(2:end);
dt=diff(t); duration=sum(dt(use));
if duration==0
    stats=struct('status',"unavailable",'reason',"No valid adjacent samples",'duration_s',0,'mean',[],'rms',[],'maximum',[]);
    return
end
a=error(1:end-1,:); b=error(2:end,:);
supported=valid & ([use;false]|[false;use]);
stats=struct('status',"available",'reason',"",'duration_s',duration, ...
    'mean',sum(dt(use).*(a(use,:)+b(use,:))/2,1)/duration, ...
    'rms',sqrt(sum(dt(use).*(a(use,:).^2+b(use,:).^2)/2,1)/duration), ...
    'maximum',max(abs(error(supported,:)),[],1));
end
