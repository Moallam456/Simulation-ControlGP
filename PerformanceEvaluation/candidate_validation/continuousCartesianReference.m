function [p,R,v,speed,acceleration,progress,segment] = continuousCartesianReference(plan,t)
%CONTINUOUSCARTESIANREFERENCE Evaluate the existing fixture and orientation laws.
t=t(:);
profiles=plan.profiles;
starts=arrayfun(@(x) x.time(1),profiles);
ends=arrayfun(@(x) x.time(end),profiles);
segment=discretize(min(max(t,starts(1)),ends(end)),[starts ends(end)]);
progress=zeros(size(t)); speed=progress; acceleration=progress;
p=zeros(numel(t),3); v=p;
R0=plan.poseDesired(1:3,1:3,1);
R=repmat(R0,1,1,numel(t));
recorded = isfield(plan,'taughtOrientation');
for k=1:numel(profiles)
    selection=segment==k;
    if ~any(selection), continue; end
    profile=profiles(k);
    [s,sd,sdd]=evaluateSCurveReference(profile.info,t(selection)-starts(k));
    progress(selection)=s;
    speed(selection)=profile.length*sd;
    acceleration(selection)=profile.length*sdd;
    if isfield(plan,'arc')
        arc=plan.arc;
        theta=arc.thetaTotal*s.';
        p(selection,:)=(arc.center(:)+arc.radius*(arc.e1(:)*cos(theta)+arc.e2(:)*sin(theta))).';
        direction=sign(arc.thetaTotal)*(-arc.e1(:)*sin(theta)+arc.e2(:)*cos(theta)).';
        v(selection,:)=speed(selection).*direction;
        if recorded
            if plan.path.type=="circle"
                atEnd = t>=ends(end);
                p(atEnd,:) = repmat(plan.path.endPoint,nnz(atEnd),1);
            end
            continue
        end
        if plan.path.type=="circle"
            p(t>=ends(end),:)=repmat(plan.path.endPoint,nnz(t>=ends(end)),1);
            sweep=plan.orientationSweep;
        else
            sweep=arc.thetaTotal;
        end
        % Existing path-induced rotation followed by the shortest leftover twist.
        pathAtEnd=axang2rotm([arc.axis(:).',sweep]);
        leftoverMatrix=plan.poseDesired(1:3,1:3,end)*(pathAtEnd*R0).';
        if norm(leftoverMatrix-eye(3),'fro')<=32*eps
            leftover=[1 0 0 0];
        else
            leftover=rotm2axang(leftoverMatrix);
        end
        twist=axang2rotm([repmat(leftover(1:3),numel(s),1),s*leftover(4)]);
        pathRotation=axang2rotm([repmat(arc.axis(:).',numel(s),1),s*sweep]);
        R(:,:,selection)=pagemtimes(twist,pagemtimes(pathRotation,R0));
    else
        direction=plan.waypoints(k+1,:)-plan.waypoints(k,:);
        p(selection,:)=plan.waypoints(k,:)+s.*direction;
        v(selection,:)=speed(selection).*direction/norm(direction);
        if ~recorded && numel(profiles)==1
            rotation=rotm2axang(R0.'*plan.poseDesired(1:3,1:3,end));
            R=pagemtimes(R0,axang2rotm([repmat(rotation(1:3),numel(s),1),s*rotation(4)]));
        end
    end
end
if recorded
    R = evaluateTaughtOrientation(plan.taughtOrientation,progress,segment);
end
end
