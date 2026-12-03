function r=run_demo(folder)
root=fileparts(mfilename('fullpath')); addpath(root);
t=(0:0.002:2)'; n=numel(t); p=[0.05*t zeros(n,2)];
g=struct('type','line','startPoint',p(1,:),'endPoint',p(end,:));
d=struct('t',t,'pDesired',p,'pActual',p+[0 .002 0],'path',g,'source','synthetic','status','complete','vDesired',repmat([.05 0 0],n,1),'vActual',repmat([.05 0 0],n,1),'weldMask',true(n,1));
r=pe.evaluate(d); disp(r.summary);
if nargin<1, folder=fullfile(root,'Results',char("DEMO_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')))); end
pe.export(r,d,folder); fprintf('Saved: %s\n',folder);
end
