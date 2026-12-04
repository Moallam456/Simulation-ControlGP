function checks=run_metric_verification(destination)
%RUN_METRIC_VERIFICATION Known-answer verification for the reusable M2-M4 metrics.
if nargin<1, destination=""; end
results=tests();
checks=struct2table(results);
disp(checks(:,{'ID','Passed'}));
if strlength(string(destination))>0, writetable(checks,destination); end
assert(all(checks.Passed),'pe:Verification','Some known-answer checks failed.');
end

function checks=tests()
definitions={ ...
    'A01',@seams; 'A02',@offsets; 'A03',@repeatPath; 'A04',@planeRejections; ...
    'A05',@timeLag; 'A06',@circlePlanes; 'B01',@poses; 'B02',@angles; 'C01',@cruise; ...
    'C02',@repeatSpeed; 'C03',@missingCruise; 'C04',@attainedCruiseWindow; 'D01',@stabilization; ...
    'D02',@observation; 'E01',@corners; 'E02',@reorientation; ...
    'F01',@torch; 'F02',@missingWeldGeometry; 'G01',@joint; ...
    'G02',@power; 'G03',@hermite; 'G04',@dynamics; 'G05',@conditioning};
checks=repmat(struct('ID',"",'Passed',false,'Message',""),size(definitions,1),1);
for i=1:size(definitions,1)
    checks(i).ID=string(definitions{i,1});
    try
        definitions{i,2}();
        checks(i).Passed=true;
    catch failure
        checks(i).Message=string(failure.message);
        fprintf(2,'%s %s\n',checks(i).ID,getReport(failure,'basic','hyperlinks','off'));
    end
end
end

function seams()
a=line();
assertClose(pe.pathDistance([-1 0 0; .5 0 0;2 0 0],a),[1;0;1]);
arc=struct('type',"arc",'startPoint',[1 0 0],'endPoint',[0 1 0],'center',[0 0 0], ...
    'normal',[0 0 1],'sweep_rad',pi/2);
assertClose(pe.pathDistance([sqrt(.5) sqrt(.5) 0;-1 0 0],arc),[0;sqrt(2)]);
arc.type="circle"; arc.endPoint=[1 0 0]; arc.sweep_rad=-2*pi;
assertClose(pe.pathDistance([0 -1 0;0 2 .5],arc),[0;sqrt(1.25)]);
g=struct('type',"polyline",'vertices',[0 0 0;1 0 0;1 1 0],'endPoint',[1 1 0]);
assertClose(pe.pathDistance([.5 .2 0;1.2 .5 0],g),[.2;.2]);
end

function offsets()
d=trial([0;1;2]);
d.pActual=d.pDesired+[0 .002 -.001];
r=pe.evaluateTrial(d);
assertClose(r.path.trackingXYZ.mean,[0 2 -1]);
assertClose(r.path.trackingNorm.rms,sqrt(5));
assertClose(r.path.rms,sqrt(5));
assertClose(r.path.trackingNorm.maximum,sqrt(5));
perfect=pe.evaluateTrial(trial([0;1;2]));
assertClose([perfect.path.rms perfect.path.trackingNorm.rms perfect.path.coverage_pct],[0 0 100]);
s=pe.trackingStats([0;1;3],[0;1;1]);
assertClose([s.mean s.rms],[5/6 sqrt(5/6)]);
end

function repeatPath()
p=[0 0 0;1 0 0];
runs=repmat(struct('p',p,'R',[]),1,3);
runs(1).p=p+[0 .001 0]; runs(2).p=p+[0 .001 0]; runs(3).p=p+[0 .004 0];
for j=1:3, runs(j).R=repmat(rotzManual(deg2rad(j)),1,1,2); end
r=pe.pathRepeatability(line(),[.25;.75],runs,repmat(eye(3),1,1,2));
assertClose(r.ATp_mm,2);
assertClose(r.RTp_mm,4/3+sqrt(3));
assertClose(r.AngularAT_deg,[0 0 2]);
assertClose(r.AngularRT_deg,[0 0 3]);
runs(1).p=p+[0 -.002 0]; runs(2).p=p; runs(3).p=p+[0 .002 0];
r=pe.pathRepeatability(line(),.5,runs);
assertClose([r.ATp_mm r.RTp_mm],[0 4/3+2*sqrt(3)]);
end

function planeRejections()
x=struct('p',[0 0 0; .2 0 0]);
y=struct('p',[0 0 0; 1 0 0; 0 0 0]);
m=pe.pathRepeatability(line(),.5,[x x]);
a=pe.pathRepeatability(line(),.5,[y y]);
assert(m.status=="unavailable" && a.status=="unavailable" && all(a.intersections=="ambiguous",'all'));
end

function timeLag()
d=trial([0;1;2;3]);
d.pActual(:,1)=max(d.pDesired(:,1)-.1,0);
r=pe.evaluateTrial(d);
assertClose(r.path.maximum,0);
assertClose(r.path.trackingNorm.maximum,100);
end

function circlePlanes()
path=struct('type',"circle",'startPoint',[1 0 0],'endPoint',[1 0 0], ...
    'center',[0 0 0],'normal',[0 0 1]);
angle=linspace(0,2*pi,101).';
p=[cos(angle) sin(angle) zeros(size(angle))];
run(1).p=p;
run(2).p=p+[0 0 .001];
r=pe.pathRepeatability(path,[pi/2;pi;3*pi/2],run);
assertClose([r.ATp_mm r.RTp_mm],[.5 .5]);
run(1).p=flipud(run(1).p);
r=pe.pathRepeatability(path,pi/2,run);
assert(r.status=="unavailable" && r.intersections(1,1)=="wrong_direction");
end

function poses()
p=[.001 0 0;.001 0 0;.004 0 0];
R=cat(3,rotzManual(deg2rad(1)),rotzManual(deg2rad(2)),rotzManual(deg2rad(3)));
r=pe.poseRepeatability([0 0 0],p,eye(3),R);
assertClose([r.APp_mm r.RPp_mm],[2 4/3+sqrt(3)]);
assertClose(r.signedAPxyz_mm,[2 0 0]);
assertClose(r.angular.mean_deg,[0 0 2]);
end

function angles()
e=pe.angleComponents(rotzManual(deg2rad(179)),rotzManual(deg2rad(-179)));
assertClose(rad2deg(e),[0 0 2]);
r=[0 0 1;0 1 0;-1 0 0];
a=pe.angularSummary(r,cat(3,r,r));
assert(a.componentStatus=="unavailable");
assertClose(a.SO3_deg,[0;0]);
end

function cruise()
t=(0:10)';
d=trial(t);
d.vDesired=repmat([.1 0 0],numel(t),1);
d.vActual=repmat([.095 0 0],numel(t),1);
r=pe.evaluateTrial(d,struct('commandSpeed_m_s',.1,'cruiseTolerance_m_s',1e-8));
assertClose([r.cruise.AV_pct r.velocity.mean r.velocity.vector.mean r.path.seamVelocity.mean],[-5 -5 -5 0 0 95]);
d.vActual(t>=5,1)=.105;
r=pe.evaluateTrial(d,struct('commandSpeed_m_s',.1,'cruiseTolerance_m_s',1e-8));
assertClose(r.cruise.FV_mm_s,10);
end

function repeatSpeed()
m=repmat(struct('pathRun',struct('p',[]),'pose',struct('status',"unavailable"), ...
    'corner',struct('status',"unavailable"),'cruise',struct('status',"available",'command_m_s',.1, ...
    'mean_m_s',.095,'FV_mm_s',10)),1,2);
m(2).cruise.mean_m_s=.105;
r=pe.evaluateCampaign(num2cell(m),struct());
assertClose([r.velocity.AV_pct r.velocity.RV_pct r.velocity.FV_mm_s],[0 15*sqrt(2) 10]);
end

function missingCruise()
d=trial((0:10)');
d.vDesired=repmat([.02 0 0],numel(d.t),1); d.vActual=d.vDesired;
r=pe.evaluateTrial(d,struct('commandSpeed_m_s',.1,'cruiseTolerance_m_s',1e-8));
assert(r.cruise.status=="unavailable");
end

function attainedCruiseWindow()
t=(0:10)';
d=trial(t); d.pActual(:,1)=.1*t-.1;
d.vDesired=.1*ones(11,1).*[1 0 0];
d.vActual=(.03+.01*t).*[1 0 0];
r=pe.evaluateTrial(d,struct('commandSpeed_m_s',.1,'cruiseTolerance_m_s',1e-8));
assertClose(r.cruise.window_s,[3.5;8.5]);
assertClose([r.cruise.AV_pct r.cruise.FV_mm_s],[-10 50]);
end

function stabilization()
t=(0:7)';
x=[-2 0 2 0 0 0 0 0]'*.001;
cfg=settle();
r=pe.settlingMetrics(t,[x zeros(8,2)],cfg);
assertClose([r.firstEntry_s r.sustainedEntry_s r.stabilization_s r.overshoot_mm],[.5 2.5 2 2]);
x=[-2 -1 -.5 0 0 0 0 0]'*.001;
r=pe.settlingMetrics(t,[x zeros(8,2)],cfg);
assertClose([r.stabilization_s r.overshoot_mm],[0 0]);
r2=r; r2.stabilization_s=2; r2.overshoot_mm=2;
stub=struct('pathRun',struct('p',[]),'pose',r,'cruise',struct('status',"unavailable"),'corner',struct('status',"unavailable"));
next=stub; next.pose=r2;
campaign=pe.evaluateCampaign({stub,next},struct('commandedPosition_m',[0 0 0]));
assertClose([campaign.stabilization.mean_s campaign.stabilization.worstOvershoot_mm],[1 2]);
end

function observation()
t=(0:7)'; cfg=settle(); cfg.tail_s=5;
m=pe.settlingMetrics(t,zeros(8,3),cfg);
cfg.status="timeout";
x=pe.settlingMetrics(t,zeros(8,3),cfg);
assert(m.status=="unavailable" && x.status=="unavailable" && x.outcome=="timeout");
end

function corners()
c=struct('point',[0 0 0],'incoming',[1 0 0],'outgoing',[0 1 0], ...
    'window_s',[0 2],'outgoingExtent_m',1,'testMode',"stop-at-corner",'stopTime_s',1,'commandSpeed_m_s',1);
t=[0;1;2];
r=pe.cornerMetrics(t,[-1 0 0;-.2 .2 0;0 1 0],[1 0 0;0 0 0;0 1 0],c);
assertClose([r.CR_mm r.CO_mm r.StopSpeed_mm_s r.SpeedReduction_pct],[sqrt(.08)*1000 0 0 100]);
r=pe.cornerMetrics(t,[-1 0 0;.2 .4 .1;0 1 0],[],c);
assertClose(r.CO_mm,1000*sqrt(.05));
end

function reorientation()
d=trial([0;1;2]);
a=pe.evaluateTrial(d);
d.pActual=d.pDesired+[0 .002 0]; b=pe.evaluateTrial(d);
r=pe.evaluateCampaign({a,a,b,b},struct('path',line(),'stations_m',.5, ...
    'orientationLabels',["constant","constant","changing","changing"]));
assertClose(r.reorientation.DeltaATp_mm,2);
end

function torch()
t=[0;1;2]; x=[0;.5;1];
p=[x+.02 .03*ones(3,1) .10*ones(3,1)];
d=[x zeros(3,2)];
R=repmat(eye(3),1,1,3);
cfg=struct('seamNormal_base',[0 0 1],'axis_tool',[0 1 -1], ...
    'tipOffset_tool_m',[0 0 -.02], 'surfaceVertices_base_m',[-1 -1 0;2 -1 0;2 1 0;-1 1 0], ...
    'targetWorkTravel_rad',[pi/6 0],'windowKind',"planned");
r=pe.weldingMetrics(t,p,R,d,line(),cfg,true(3,1));
assertClose(r.deviation.mean,[20 30 100]);
assertClose(r.inclination.mean,[45 0]);
assertClose(r.angleError.mean,[15 0]);
assertClose(r.ctwd.mean,80*sqrt(2));
end

function missingWeldGeometry()
d=trial([0;1;2]);
r=pe.evaluateTrial(d,struct('welding',struct('windowKind',"measured")));
assert(r.welding.status=="unavailable");
end

function joint()
d=trial((0:2)'); n=numel(d.t);
d.qActual=.1*ones(n,6); d.qCommand=zeros(n,6);
d.qdActual=ones(n,6); d.qdCommand=.5*ones(n,6);
d.qdUnlimited=[2*ones(1,6);d.qdCommand(2:3,:)]; d.qddActual=[zeros(1,6);ones(1,6);3*ones(1,6)];
d.torque=2*ones(n,6);
rating=struct('values',2*ones(1,6),'source',"fixture",'status',"provisional");
torqueRating=rating; torqueRating.values=4*ones(1,6);
r=pe.actuatorMetrics(d,struct('velocityRating',rating,'torqueRating',torqueRating,'saturationTolerance_rad_s',1e-9),true(n,1));
assertClose(r.position.mean,.1*ones(1,6)); assertClose(r.velocity.rms,.5*ones(1,6));
assertClose(r.sampledJerk.rms,sqrt(2.5)*ones(1,6));
assertClose(r.velocityUtilization.maximum,50*ones(1,6)); assertClose(r.torqueUtilization.maximum,50*ones(1,6));
assertClose(r.saturation.duration_s,ones(1,6)); assertClose(r.saturation.peakDifference_rad_s,1.5*ones(1,6));
end

function power()
t=(0:2)'; d=trial(t); d.torque=ones(3,6); d.qdActual=[-2;2;2].*ones(1,6);
d.torqueBoundary="joint"; d.jointVelocityBoundary="joint";
d.voltage=[2;2;2]; d.current=[-1;1;1]; d.currentBoundary="motor-terminal"; d.voltageBoundary="motor-terminal";
r=pe.actuatorMetrics(d,struct(),true(3,1));
assertClose([r.mechanical.positive_J(1) r.mechanical.negative_J(1) r.mechanical.net_J(1)],[2.5 -.5 2]);
assertClose([r.electrical.positive_J r.electrical.negative_J r.electrical.net_J],[2.5 -.5 2]);
d.voltageBoundary="dc-bus";
r=pe.actuatorMetrics(d,struct(),true(3,1)); assert(~isfield(r,'electrical'));
end

function hermite()
d=trial((0:2)');
d.hermiteKnots=struct('t',d.t,'q',[0;1;3].*ones(1,6),'v',zeros(3,6));
r=pe.actuatorMetrics(d,struct(),true(3,1));
assertClose(r.hermite.intervalJerk_rad_s3(:,1),[-12;-24]);
assertClose(r.hermite.accelerationJump_rad_s2(1,1),18);
end

function dynamics()
robot=rigidBodyTree('DataFormat','row');
robot.Gravity=[0 0 0];
for k=1:6
    body=rigidBody("j"+k); body.Joint=rigidBodyJoint("j"+k,"revolute");
    if k==1, parent=robot.BaseName; else, parent="j"+(k-1); end
    addBody(robot,body,parent);
end
d=trial((0:2)'); d.qActual=zeros(3,6); d.qdActual=zeros(3,6); d.qddActual=zeros(3,6);
r=pe.actuatorMetrics(d,struct('robotModel',robot,'tcp','j6'),true(3,1));
assertClose(r.requiredTorqueModel_Nm,zeros(3,6));
end

function conditioning()
robot=rigidBodyTree('DataFormat','row');
for k=1:6
    body=rigidBody("j"+k); body.Joint=rigidBodyJoint("j"+k,"revolute");
    if k==1, parent=robot.BaseName; else, parent="j"+(k-1); end
    addBody(robot,body,parent);
end
d=trial((0:2)'); d.qActual=zeros(3,6);
r=pe.actuatorMetrics(d,struct('robotModel',robot,'tcp','j6','positionLimits_rad',repmat([-1 2],6,1)),true(3,1));
assertClose(r.minimumScaledSingularValue,0); assert(isinf(r.maximumScaledCondition));
assertClose(r.positionLimitMargin_rad,ones(1,6));
end

function d=trial(t)
n=numel(t);
d=struct('t',t(:),'trial',struct('trialID',"fixture"),'path',line(), ...
    'pDesired',[linspace(0,1,n).' zeros(n,2)],'execution',struct('executing',true(n,1)));
d.pActual=d.pDesired;
end

function g=line()
g=struct('type',"line",'startPoint',[0 0 0],'endPoint',[1 0 0]);
end

function s=settle()
s=struct('status',"complete",'completion_s',4,'plannedEnd_s',3,'searchStart_s',0, ...
    'band_m',.001,'tail_s',2,'finalWindow_s',2,'goal',[0 0 0]);
end

function R=rotzManual(a)
R=[cos(a) -sin(a) 0;sin(a) cos(a) 0;0 0 1];
end

function assertClose(actual,expected)
assert(isequal(size(actual),size(expected)) && all(abs(actual-expected)<1e-7,'all'), ...
    'pe:KnownAnswer','Expected %s; found %s.',mat2str(expected,12),mat2str(actual,12));
end
