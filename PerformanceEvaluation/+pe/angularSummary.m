function out = angularSummary(target,actual)
%ANGULARSUMMARY Report circular component accuracy, sample dispersion and SO(3).
n=size(actual,3);
target=repmat(target,1,1,n);
[e,valid]=pe.angleComponents(target,actual);
out.SO3_deg=pe.rotationError(target,actual,n);
out.componentStatus="unavailable";
out.reason="Euler singularity, indeterminate circular mean, or fewer than two observations";
out.mean_deg=[]; out.threeSampleStd_deg=[];
if n<2 || ~all(valid), return; end
c=mean(cos(e),1); s=mean(sin(e),1);
if any(hypot(c,s)<1e-8), return; end
center=atan2(s,c);
residual=atan2(sin(e-center),cos(e-center));
out.componentStatus="available"; out.reason="";
out.mean_deg=rad2deg(center); out.threeSampleStd_deg=3*rad2deg(std(residual,0,1));
end
