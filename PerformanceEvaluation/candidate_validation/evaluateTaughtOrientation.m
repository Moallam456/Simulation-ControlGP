function rotations = evaluateTaughtOrientation(model,progress,segment)
%EVALUATETAUGHTORIENTATION Evaluate shortest geodesics and C1 circular corrections.
s = min(max(progress(:),0),1);
if model.circular
    segment = discretize(s,model.anchors);
    left = reshape(model.anchors(segment),[],1);
    right = reshape(model.anchors(segment+1),[],1);
    fraction = (s-left)./(right-left);
    % Geodesic de Casteljau evaluation on SO(3).
    a = interpolate(model.frames(:,:,segment),model.leftControl(:,:,segment),fraction);
    b = interpolate(model.leftControl(:,:,segment),model.rightControl(:,:,segment),fraction);
    c = interpolate(model.rightControl(:,:,segment),model.frames(:,:,segment+1),fraction);
    rotations = interpolate(interpolate(a,b,fraction),interpolate(b,c,fraction),fraction);
    nominal = axang2rotm([repmat(model.axisSweep(1:3),numel(s),1),model.axisSweep(4)*s]);
    rotations = pagemtimes(pagemtimes(nominal,model.rotations(:,:,1)),rotations);
else
    segment = segment(:);
    fraction = s;
    increment = model.increment(segment,:);
    delta = axang2rotm([increment(:,1:3),increment(:,4).*s]);
    rotations = pagemtimes(model.frames(:,:,segment),delta);
end

function r = interpolate(a,b,u)
increment = rotm2axang(pagemtimes(a,'transpose',b,'none'));
assert(all(abs(increment(:,4)-pi)>1e-8),'TrajectoryOrientation:AmbiguousHalfTurn', ...
    'A circular orientation correction encounters an ambiguous half turn.');
r = pagemtimes(a,axang2rotm([increment(:,1:3),increment(:,4).*u]));
end
atLeft = fraction==0;
atRight = fraction==1;
rotations(:,:,atLeft) = model.rotations(:,:,segment(atLeft));
rotations(:,:,atRight) = model.rotations(:,:,segment(atRight)+1);
end
