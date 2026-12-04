function r=cruiseMetrics(t,pDesired,vActual,vDesired,path,command,tolerance,valid)
%CRUISEMETRICS Central-half stable-speed statistics for a finite linear test.
r=struct('status',"unavailable",'reason',"Linear path with explicit positive speed and cruise tolerance required");
if string(path.type)~="line" || ~isscalar(command) || ~isfinite(command) || command<=0 || ...
        ~isscalar(tolerance) || ~isfinite(tolerance) || tolerance<0
    return
end
g=pe.pathGeometry(path);
[origin,direction]=pe.pathAt(path,0);
s=(pDesired-origin)*direction.';
valid=valid(:)&all(isfinite([pDesired vActual vDesired]),2);
r.reason="Central 50% lacks complete valid stable-speed coverage";
left=crossing(s,.25*g.length); right=crossing(s,.75*g.length);
if isempty(left)||isempty(right)||left(1)+left(2)>=right(1)+right(2), return; end
indices=left(1):right(1)+1;
if any(~valid(indices)) || any(diff(s(indices))<-1e-12), return; end
tv = [mix(t,left);t(left(1)+1:right(1));mix(t,right)];
va = [mix(vActual,left);vActual(left(1)+1:right(1),:);mix(vActual,right)];
vd = [mix(vDesired,left);vDesired(left(1)+1:right(1),:);mix(vDesired,right)];
[~,keep]=unique(tv,'stable'); tv=tv(keep);
if numel(tv)<2 || any(vecnorm(vd(keep,:)-command*direction,2,2)>tolerance), return; end
speed=vecnorm(va(keep,:),2,2);
r.status="available"; r.reason=""; r.window_s=tv([1 end]);
r.mean_m_s=trapz(tv,speed)/(tv(end)-tv(1));
r.AV_pct=100*(r.mean_m_s-command)/command;
r.FV_mm_s=1000*(max(speed)-min(speed));
r.command_m_s=command;
end

function found=crossing(s,target)
i=find(isfinite(s(1:end-1)) & isfinite(s(2:end)) & ...
    s(1:end-1)<=target & s(2:end)>target);
if isempty(i) && s(end)==target && s(end-1)<target, i=numel(s)-1; end
if numel(i)~=1, found=[]; return; end
found=[i,(target-s(i))/(s(i+1)-s(i))];
end

function y=mix(x,c)
y=x(c(1),:)+c(2)*(x(c(1)+1,:)-x(c(1),:));
end
