function d=fromSimulink(out,ref,path,cfg)
% cfg.map maps canonical names to logsout names. ref.t, ref.pDesired required.
% Optional reference qDesired/qdDesired/vDesired (NxC). No extrapolation.
logs=out.logsout; m=cfg.map;
[t,p]=readSignal(logs,m.pActual,3); d=struct('t',t,'pActual',p,'path',path,'source',cfg.source,'status',cfg.status);
if isfield(m,'tRef'), [tt,x]=readSignal(logs,m.tRef,1); tr=align(tt,x,t,'previous'); else, tr=t; end
assert(all(diff(tr)>=-1e-10),'Reference clock reverses');
d.tRef=tr; rt=ref.t(:); assert(all(diff(rt)>0),'Invalid reference timestamps');
assert(min(tr)>=rt(1)-1e-9 && max(tr)<=rt(end)+1e-9,'Reference clock outside reference; supply explicit hold clock');
tr=max(rt(1),min(rt(end),tr));
for f={'pDesired','qDesired','qdDesired','vDesired'}
    k=f{1}; if isfield(ref,k), d.(k)=align(rt,ref.(k),tr,'linear'); end
end
for f={'qActual','qdActual','qddActual','jerkActual','torque','qCommand','vActual'}
    k=f{1}; if isfield(m,k), c=6; if strcmp(k,'vActual'), c=3; end; [tt,x]=readSignal(logs,m.(k),c); method='linear'; if strcmp(k,'qCommand'), method='previous'; end; d.(k)=align(tt,x,t,method); end
end
if isfield(ref,'weldMask'), d.weldMask=align(rt,double(ref.weldMask(:)),tr,'previous')>0.5; end
% Orientation can be supplied directly on the aligned grid; avoid linear interpolation of rotation matrices.
if isfield(cfg,'RActual') && isfield(cfg,'RDesired'), d.RActual=cfg.RActual; d.RDesired=cfg.RDesired; end
end
function [t,x]=readSignal(logs,name,c)
s=logs.getElement(name).Values; t=s.Time(:); x=zeros(numel(t),c);
for i=1:numel(t), x(i,:)=reshape(getdatasamples(s,i),1,c); end
assert(all(isfinite(t)) && all(diff(t)>0) && all(isfinite(x),'all'),'Invalid logged signal');
end
function x=align(t,y,tq,method)
assert(size(y,1)==numel(t) && all(isfinite(y),'all'),'Invalid reference data');
assert(min(tq)>=t(1)-1e-9 && max(tq)<=t(end)+1e-9,'Signal does not cover analysis window');
x=interp1(t,y,max(t(1),min(t(end),tq)),method);
end
