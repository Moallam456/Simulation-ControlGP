function [r,velocityError] = candidateReferenceMetrics(d,plan)
%CANDIDATEREFERENCEMETRICS Score archived or reconstructed commands on true time.
[d.pDesired,d.RDesired,d.vDesired,speed] = continuousCartesianReference(plan,d.t);
d.weldMask=abs(speed-plan.settings.Speed)<=plan.settings.Speed*1e-9;
r=pe.evaluate(d);
velocityError=1000*vecnorm(d.vActual-d.vDesired,2,2);
r.summary.VectorVelocityRMS_mm_s=sqrt(trapz(d.t,velocityError.^2)/(d.t(end)-d.t(1)));
r.summary.VectorVelocityMax_mm_s=max(velocityError);
end
