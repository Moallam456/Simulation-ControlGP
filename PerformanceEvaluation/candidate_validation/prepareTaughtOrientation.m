function model = prepareTaughtOrientation(rotations,arc,points,closed)
%PREPARETAUGHTORIENTATION Build shortest SO(3) increments through taught frames.
model.rotations = rotations;
model.circular = ~isempty(arc);
if model.circular
    radial = points.'-arc.center(:);
    signed = atan2(arc.e2(:).'*radial,arc.e1(:).'*radial)*sign(arc.thetaTotal);
    anchors = mod(signed,2*pi)/abs(arc.thetaTotal);
    anchors(1) = 0;
    if closed
        [anchors,order] = sort(anchors);
        rotations = rotations(:,:,order);
        anchors(end+1) = 1;
        rotations(:,:,end+1) = rotations(:,:,1);
    else
        anchors(end) = 1;
    end
    assert(all(diff(anchors)>1e-10),'TrajectoryOrientation:DegenerateAnchors', ...
        'Taught angular positions must be distinct and in the arc sweep.');
    model.anchors = anchors;
    model.rotations = rotations;
    model.axisSweep = [arc.axis(:).',arc.thetaTotal];
    nominal = axang2rotm([repmat(model.axisSweep(1:3),numel(anchors),1),arc.thetaTotal*anchors(:)]);
    nominal = pagemtimes(nominal,rotations(:,:,1));
    frames = pagemtimes(nominal,'transpose',rotations,'none');
else
    frames = rotations;
end
model.frames = frames;
model.increment = rotm2axang(pagemtimes(frames(:,:,1:end-1),'transpose',frames(:,:,2:end),'none'));
assert(all(abs(model.increment(:,4)-pi)>1e-8),'TrajectoryOrientation:AmbiguousHalfTurn', ...
    'A 180 degree correction has an ambiguous shortest rotation. Teach another orientation.');
if model.circular
    % Use one body-frame tangent per anchor, shared by its adjacent cubics.
    % The endpoint tangent is periodic for a closed circle.
    widths = diff(model.anchors(:));
    forward = model.increment(:,1:3).*model.increment(:,4)./widths;
    tangent = [forward(1,:);(widths(2:end).*forward(1:end-1,:)+ ...
        widths(1:end-1).*forward(2:end,:))./(widths(1:end-1)+widths(2:end));forward(end,:)];
    if closed
        tangent(1,:) = (widths(1)*forward(end,:)+widths(end)*forward(1,:))/(widths(1)+widths(end));
        tangent(end,:) = tangent(1,:);
    end
    model.leftControl = pagemtimes(frames(:,:,1:end-1),rotationVector(tangent(1:end-1,:).*widths/3));
    model.rightControl = pagemtimes(frames(:,:,2:end),rotationVector(-tangent(2:end,:).*widths/3));
end
end

function r = rotationVector(v)
angle = vecnorm(v,2,2);
assert(all(angle<pi-1e-8),'TrajectoryOrientation:AmbiguousHalfTurn', ...
    'Adjacent taught orientations require an unresolvable cubic tangent.');
axis = repmat([1 0 0],numel(angle),1);
nonzero = angle>0;
axis(nonzero,:) = v(nonzero,:)./angle(nonzero);
r = axang2rotm([axis,angle]);
end
