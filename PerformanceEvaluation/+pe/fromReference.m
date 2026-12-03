function d=fromReference(robot,t,q,pDesired,path,tcp,qd,vDesired)
% Independent reference reconstruction using Robotics System Toolbox rigidBodyTree.
% robot.DataFormat must be row. q and qd are N-by-6.
t=t(:); n=numel(t); assert(isequal(size(q),[n 6]),'Joint dimensions');
d=struct('t',t,'pDesired',pDesired,'pActual',zeros(n,3),'path',path,'source','reference','status','complete','qActual',q,'qDesired',q);
d.RActual=zeros(3,3,n); d.vActual=zeros(n,3);
for k=1:n
    T=getTransform(robot,q(k,:),tcp); d.pActual(k,:)=T(1:3,4)'; d.RActual(:,:,k)=T(1:3,1:3);
    if nargin>=7 && ~isempty(qd), J=geometricJacobian(robot,q(k,:),tcp); d.vActual(k,:)=(J(4:6,:)*qd(k,:)')'; end
end
if nargin>=7 && ~isempty(qd), d.qdActual=qd; else, d=rmfield(d,'vActual'); end
if nargin>=8 && ~isempty(vDesired), d.vDesired=vDesired; end
% No desired joint tracking error is meaningful for a reference-only reconstruction.
d=rmfield(d,'qDesired');
end
