function fixtures = workspaceRobustnessFixtures(tcpFK)
%WORKSPACEROBUSTNESSFIXTURES Fixed taught inputs in the welding TCP base frame.
% No random draw, endpoint search, replacement or automatic repair.
seeds=[30 -45 10 20 -30 45;
      -72 -60 35 -15 -42 5;
      105 -35 15 35 -50 -50;
      -20 -78 -18 30 -22 60;
      45 -30 48 -70 -12 25;
      -100 -50 15 28 -6 12];
fixtures=struct('id',{},'kind',{},'expected',{},'feature',{},'request',{});
kinds=["line","arc","circle","multi"];
for k=1:numel(kinds)
    kind=kinds(k);
    for i=1:size(seeds,1)
        q=deg2rad(seeds(i,:));
        T=tcpFK(q);
        p=T(1:3,4).';
        radial=[p(1:2) 0]; radial=radial/norm(radial);
        tangent=[-radial(2) radial(1) 0];
        vertical=[0 0 1];
        request=struct('startJoints_rad',q,'points_m',p);
        switch kind
            case "line"
                lengths=[.012 .075 .155 .265 .49 .036];
                travel=-radial*cosd(20*i)+tangent*sind(20*i);
                travel=travel+(-1)^i*.22*vertical;
                request.points_m=[p;p+lengths(i)*travel/norm(travel)];
                feature="line "+lengths(i)+" m";
            case {"arc","circle"}
                radii=[.015 .037 .068 .11 .16 .028];
                sweeps=[55 92 130 163 205 260];
                % The center is displaced inwards or in an inclined plane.
                u=cosd(12*(i-1))*radial+sind(12*(i-1))*vertical;
                v=tangent;
                if kind=="arc"
                    theta=deg2rad([0 sweeps(i)*.43 sweeps(i)]).';
                    feature="radius "+radii(i)+" m, sweep "+sweeps(i)+" deg";
                else
                    theta=deg2rad([0 90 180]).';
                    request.direction=(-1)^(i-1);
                    feature="radius "+radii(i)+" m, direction "+request.direction;
                end
                request.points_m=p+radii(i)*((cos(theta)-1).*u+sin(theta).*v);
            otherwise
                legs={ [.014 .022], [.037 .060 .028], [.060 .110 .072 .091], ...
                    [.19 .085 .145], [.245 .16 .08 .135 .075], [.036 .025 .055] };
                n=numel(legs{i});
                directions=[-radial; .35*-radial+.94*tangent; .65*radial+.76*vertical; ...
                    -.6*tangent-.8*vertical; .55*radial-.83*tangent];
                directions=directions(1:n,:);
                directions=directions./vecnorm(directions,2,2);
                request.points_m=[p;p+cumsum(legs{i}(:).*directions,1)];
                feature=n+" stopped segments";
        end
        fixtures(end+1)=struct('id',kind+"-"+compose('%02d',i), ...
            'kind',kind,'expected',"candidate",'feature',feature,'request',request); %#ok<AGROW>
    end
end

q=deg2rad(seeds(1,:)); P=tcpFK(q); p=P(1:3,4).';
a=struct('startJoints_rad',q,'points_m',[p;p+[3.5 0 0]]);
fixtures(end+1)=invalid("invalid-unreachable","line","IK_FAILURE","distant Cartesian target",a);
a.points_m=[p;p+[.04 0 0];p+[.08 0 0]];
fixtures(end+1)=invalid("invalid-collinear","arc","TrajectoryInput:DegenerateCircle","collinear taught points",a);
a.points_m=[p;p+[.03 0 0];p+[.03 0 0];p+[.04 .02 0]];
fixtures(end+1)=invalid("invalid-duplicate","multi","TrajectoryInput:DuplicateWaypoint","repeated stop waypoint",a);
a.points_m=[p;p+[.03 .03 0];p+[.06 0 0]];
a.direction=0;
fixtures(end+1)=invalid("invalid-direction","circle","TrajectoryInput:Direction","unsupported circle direction",a);
a=rmfield(a,'direction'); a.startJoints_rad(1)=pi+.01;
a.points_m=[p;p+[.03 0 0]];
fixtures(end+1)=invalid("invalid-seed-limit","line","TrajectoryInput:InvalidSeed","seed outside provisional joint limits",a);
a.startJoints_rad=q; a.points_m=[p;p+[1e-6 0 0]];
fixtures(end+1)=invalid("invalid-branch-step","line","CONTINUITY_REJECTION","full line orientation change in one planning interval",a);
end

function fixture=invalid(id,kind,expected,feature,request)
fixture=struct('id',id,'kind',kind,'expected',expected,'feature',feature,'request',request);
end
