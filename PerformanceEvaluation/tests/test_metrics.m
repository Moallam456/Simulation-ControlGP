function tests=test_metrics
 tests=functiontests(localfunctions);
end
function testPose(tc)
[a,b]=pe.poseMetrics([100 200 300],[101.2 200 300;100.8 200 300;101 200.2 300;101 199.8 300;101 200 300]); verifyEqual(tc,a,1,'AbsTol',1e-10); verifyEqual(tc,b,.16+3*sqrt(.008),'AbsTol',1e-10);
end
function testLine(tc)
g=struct('type','line','startPoint',[0 0 0],'endPoint',[1 0 0]); verifyEqual(tc,pe.pathDistance([.5 .002 0;1.1 0 0],g),[.002;.1],'AbsTol',1e-12);
end
function testCircle(tc)
g=struct('type','circle','center',[0 0 0],'normal',[0 0 1],'startPoint',[1 0 0],'endPoint',[1 0 0]); verifyEqual(tc,pe.pathDistance([1.003 0 0;0 1 .004],g),[.003;.004],'AbsTol',1e-12);
end
function testArc(tc)
g=struct('type','arc','center',[0 0 0],'normal',[0 0 1],'startPoint',[1 0 0],'endPoint',[0 1 0],'sweep_rad',pi/2); verifyEqual(tc,pe.pathDistance([-1 0 0;1 0 0],g),[sqrt(2);0],'AbsTol',1e-12);
end
function testOrientation(tc)
a=5; R=[cosd(a) -sind(a) 0;sind(a) cosd(a) 0;0 0 1]; verifyEqual(tc,pe.rotationError(eye(3),R,1),5,'AbsTol',1e-10);
end
function testLag(tc)
t=[0;1;2]; p=[.01 .0 0;.02 0 0;.03 0 0]; g=struct('type','line','startPoint',[0 0 0],'endPoint',[.03 0 0]); d=struct('t',t,'pDesired',p,'pActual',p-[.005 0 0],'path',g,'source','synthetic','status','incomplete'); r=pe.evaluate(d); verifyEqual(tc,r.summary.TrackingRMS_mm,5,'AbsTol',1e-10); verifyEqual(tc,r.summary.GeometryMax_mm,0,'AbsTol',1e-10); verifyEqual(tc,r.status,"incomplete");
end
function testVelocity(tc)
t=[0;1;3]; p=[0 0 0;.05 0 0;.15 0 0]; g=struct('type','line','startPoint',p(1,:),'endPoint',p(end,:)); d=struct('t',t,'pDesired',p,'pActual',p,'path',g,'source','synthetic','status','complete','vActual',repmat([.045 0 0],3,1),'vDesired',repmat([.05 0 0],3,1),'weldMask',true(3,1)); r=pe.evaluate(d); verifyEqual(tc,r.summary.WeldSpeedRMS_mm_s,5,'AbsTol',1e-10); verifyEqual(tc,r.summary.WeldMeanSpeed_mm_s,45,'AbsTol',1e-10);
end
function testBadTime(tc)
g=struct('type','line','startPoint',[0 0 0],'endPoint',[1 0 0]); d=struct('t',[0;0],'pDesired',zeros(2,3),'pActual',zeros(2,3),'path',g,'source','synthetic','status','unknown'); try, pe.evaluate(d); catch ME, verifySubstring(tc,ME.message,'Invalid time'); return; end; verifyFail(tc,'Invalid time accepted');
end
function testPlanning(tc)
t=[0;1;2]; q=repmat(t,1,6); qd=ones(3,6); qdd=zeros(3,6); s=pe.planningMetrics(t,q,qd,qdd,repmat([-3 3],6,1)); verifyEqual(tc,s.PeakSpeed_rad_s,ones(6,1)); verifyEqual(tc,s.MinLimitMargin_rad,ones(6,1));
end
