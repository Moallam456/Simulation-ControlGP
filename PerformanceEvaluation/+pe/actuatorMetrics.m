function r=actuatorMetrics(d,options,mask)
%ACTUATORMETRICS Joint tracking, saturation and energy on matched boundaries.
t=d.t(:); n=numel(t); r=struct();
if isfield(d,'qActual') && isfield(d,'qCommand')
    r.position=pe.trackingStats(t,d.qActual-d.qCommand,mask);
end
if isfield(d,'qdActual') && isfield(d,'qdCommand')
    r.velocity=pe.trackingStats(t,d.qdActual-d.qdCommand,mask);
end
if isfield(d,'qddActual')
    r.acceleration=pe.trackingStats(t,d.qddActual,mask);
    jerk=diff(d.qddActual,1,1)./diff(t);
    valid=mask(1:end-1)&mask(2:end)&all(isfinite(jerk),2);
    r.sampledJerk_rad_s3=jerk;
    r.sampledJerk=intervalStats(jerk,diff(t),valid);
end
if isfield(d,'qdActual') && isfield(options,'velocityRating')
    r.velocityUtilization=utilization(t,d.qdActual,options.velocityRating,mask);
end
if isfield(d,'torque') && isfield(options,'torqueRating')
    r.torqueUtilization=utilization(t,d.torque,options.torqueRating,mask);
end
if isfield(d,'qdUnlimited') && isfield(d,'qdCommand') && isfield(options,'saturationTolerance_rad_s')
    tol=options.saturationTolerance_rad_s;
    assert(isscalar(tol) && isfinite(tol) && tol>=0,'pe:SaturationTolerance','Invalid saturation tolerance.');
    e=abs(d.qdUnlimited-d.qdCommand);
    valid=mask(1:end-1)&mask(2:end)&all(isfinite(e(1:end-1,:)),2);
    if any(valid)
        left=e(1:end-1,:);
        limited=left(valid,:)>tol;
        dt=diff(t);
        r.saturation=struct('duration_s',sum(dt(valid).*limited,1), ...
            'peakDifference_rad_s',max(left(valid,:).*limited,[],1), ...
            'validDuration_s',sum(dt(valid)));
    end
end
if isfield(d,'torque') && isfield(d,'qdActual') && isfield(d,'torqueBoundary') && ...
        isfield(d,'jointVelocityBoundary') && d.torqueBoundary=="joint" && d.jointVelocityBoundary=="joint"
    r.mechanical=energy(d.torque.*d.qdActual,t,mask,options,'mechanical');
end
if all(isfield(d,{'voltage','current','voltageBoundary','currentBoundary'})) && ...
        strlength(string(d.voltageBoundary))>0 && strcmp(d.voltageBoundary,d.currentBoundary)
    r.electrical=energy(d.voltage.*d.current,t,mask,options,'electrical');
    r.electrical.boundary=string(d.voltageBoundary);
end
if isfield(d,'qActual') && isfield(options,'positionLimits_rad')
    q=d.qActual(mask&all(isfinite(d.qActual),2),:);
    limit=options.positionLimits_rad;
    assert(isequal(size(limit),[6 2]) && all(isfinite(limit),'all') && all(limit(:,1)<limit(:,2)), ...
        'pe:PositionLimits','Position limits require ordered finite 6-by-2 values.');
    if ~isempty(q)
        r.positionLimitMargin_rad=min(min(q-limit(:,1).',limit(:,2).'-q),[],1);
    end
end
if isfield(d,'qActual') && isfield(options,'robotModel') && isfield(options,'tcp')
    idx=find(mask&all(isfinite(d.qActual),2));
    if ~isempty(idx)
        sigma=nan(n,1); condition=nan(n,1);
        for k=idx.'
            J=geometricJacobian(options.robotModel,d.qActual(k,:),options.tcp);
            s=svd([J(1:3,:);J(4:6,:)/1]); % metre length scaling from Experiment 05
            sigma(k)=s(end); condition(k)=s(1)/s(end);
        end
        r.minimumScaledSingularValue=min(sigma(idx));
        r.maximumScaledCondition=max(condition(idx));
        if all(isfield(d,{'qdActual','qddActual'}))
            required=nan(n,6);
            for k=idx.'
                state=[d.qdActual(k,:) d.qddActual(k,:)];
                if all(isfinite(state))
                    required(k,:)=inverseDynamics(options.robotModel,d.qActual(k,:),d.qdActual(k,:),d.qddActual(k,:));
                end
            end
            r.requiredTorqueModel_Nm=required;
            r.requiredTorqueModel=pe.trackingStats(t,required,mask);
        end
    end
end
if isfield(d,'hermiteKnots')
    knots=d.hermiteKnots;
    kernel=prepareHermiteJointCommands(knots.t,knots.q,knots.v,[]);
    kernel=structfun(@double,kernel,'UniformOutput',false);
    c=kernel.coefficients;
    h=kernel.h;
    left=2*c(:,:,3)./h.^2;
    right=(2*c(:,:,3)+6*c(:,:,4))./h.^2;
    continuous=hermiteIntervalBounds(kernel);
    r.hermite=struct('intervalJerk_rad_s3',6*c(:,:,4)./h.^3, ...
        'accelerationJump_rad_s2',left(2:end,:)-right(1:end-1,:), ...
        'peakJointSpeed_rad_s',max(continuous.peakJointSpeed,[],1), ...
        'positionMinimum_rad',min(continuous.lower,[],1),'positionMaximum_rad',max(continuous.upper,[],1));
end
end

function r=utilization(t,values,rating,mask)
assert(all(isfield(rating,{'values','source','status'})) && numel(rating.values)==size(values,2) && ...
    all(isfinite(rating.values) & rating.values>0) && strlength(string(rating.source))>0 && ...
    strlength(string(rating.status))>0,'pe:Rating','Provide positive limits and their provenance.');
r=pe.trackingStats(t,100*values./rating.values(:).',mask);
r.source=string(rating.source); r.validationStatus=string(rating.status);
end

function e=energy(power,t,mask,options,domain)
valid=mask(1:end-1)&mask(2:end)&all(isfinite(power(1:end-1,:))&isfinite(power(2:end,:)),2);
dt=diff(t); e=struct('status',"unavailable",'reason',"No valid paired samples",'duration_s',sum(dt(valid)));
if ~any(valid), return; end
a=power(1:end-1,:); b=power(2:end,:);
a=a(valid,:); b=b(valid,:); dt=dt(valid);
pos=(max(a,0)+max(b,0))/2;
cross=(a<0&b>0)|(a>0&b<0);
f=abs(a)./(abs(a)+abs(b));
pos(cross)=((a(cross)>0).*f(cross).*max(a(cross),0)+ ...
    (b(cross)>0).*(1-f(cross)).*max(b(cross),0))/2;
net=sum(dt.*(a+b)/2,1);
positive=sum(dt.*pos,1);
e.status="available"; e.reason="";
e.power_W=power; e.positive_J=positive; e.negative_J=net-positive; e.net_J=net;
e.peakPower_W=max(max(abs(a),abs(b)),[],1);
e.domain=string(domain);
if isfield(options,'energyMethodLabel'), e.label=string(options.energyMethodLabel); end
end

function r=intervalStats(x,dt,valid)
r=struct('status',"unavailable",'reason',"No adjacent acceleration samples");
if any(valid)
    d=dt(valid);
    r=struct('status',"available",'reason',"",'duration_s',sum(d), ...
        'rms',sqrt(sum(d.*x(valid,:).^2,1)/sum(d)),'maximum',max(abs(x(valid,:)),[],1));
end
end
