function r=cornerMetrics(t,p,v,corner)
%CORNERMETRICS ISO-inspired round-off and outward overshoot in a local window.
r=struct('status',"unavailable",'reason',"Explicit corner window, extent and directions required", ...
    'CR_mm',NaN,'CO_mm',NaN,'SpeedReduction_pct',NaN,'StopSpeed_mm_s',NaN);
if ~all(isfield(corner,{'point','incoming','outgoing','window_s','outgoingExtent_m','testMode'})), return; end
r.testMode=string(corner.testMode);
r.reason="Insufficient local path coverage or invalid corner geometry";
t=t(:); w=corner.window_s; origin=corner.point;
in=corner.incoming; out=corner.outgoing;
if numel(w)~=2 || w(1)>=w(2) || w(1)<t(1) || w(2)>t(end) || ...
        norm(in)==0 || norm(out)==0 || corner.outgoingExtent_m<=0, return; end
in=in/norm(in); out=out/norm(out);
normal=in-dot(in,out)*out;
if norm(normal)<1e-8, return; end
normal=normal/norm(normal);
bracket=find(t>=w(1),1); a=max(1,bracket-double(t(bracket)>w(1)));
bracket=find(t>=w(2),1); b=bracket;
if any(~isfinite(p(a:b,:)),'all'), return; end
times=[w(1);t(t>w(1)&t<w(2));w(2)];
x=interp1(t(a:b),p(a:b,:),times)-origin;
s=x*out.';
if ~any(x*in.'<0) || ~any(s>0), return; end
left=x(1:end-1,:); delta=diff(x,1,1);
u=zeros(size(delta,1),1); d2=sum(delta.^2,2); moved=d2>0;
u(moved)=min(1,max(0,-sum(left(moved,:).*delta(moved,:),2)./d2(moved)));
r.CR_mm=1000*min(vecnorm(left+u.*delta,2,2));
% Clamp each attained segment to the finite outgoing slab before testing its outward side.
co=0;
for k=1:numel(s)-1
    ds=s(k+1)-s(k);
    if ds==0
        if s(k)<0 || s(k)>corner.outgoingExtent_m, continue; end
        f=[0;1];
    else
        f=sort(([0;corner.outgoingExtent_m]-s(k))/ds);
        f=[max(f(1),0);min(f(2),1)];
        if f(1)>f(2), continue; end
    end
    pts=x(k,:)+f.*delta(k,:);
    proj=pts*out.';
    perp=pts-proj.*out;
    eligible=perp*normal.'>1e-12;
    if any(eligible) && any(proj>0), co=max(co,max(vecnorm(perp(eligible,:),2,2))); end
end
r.CO_mm=1000*co;
if ~isempty(v) && all(isfinite(v(a:b,:)),'all')
    speed=vecnorm(interp1(t(a:b),v(a:b,:),times),2,2);
    if isfield(corner,'commandSpeed_m_s') && corner.commandSpeed_m_s>0
        r.SpeedReduction_pct=100*(1-min(speed)/corner.commandSpeed_m_s);
    end
    if isfield(corner,'stopTime_s') && corner.stopTime_s>=w(1) && corner.stopTime_s<=w(2)
        r.StopSpeed_mm_s=1000*norm(interp1(t(a:b),v(a:b,:),corner.stopTime_s));
    end
end
r.status="available"; r.reason="";
end
