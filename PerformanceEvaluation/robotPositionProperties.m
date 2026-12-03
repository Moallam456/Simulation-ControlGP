function properties = robotPositionProperties(robot)
%ROBOTPOSITIONPROPERTIES Record the imported model and its provenance.
properties.id = robot.id;
properties.params = robot.params;
properties.structure = robot.structure;
properties.readiness = robot.readiness;
properties.collision = robot.collision;
properties.modelSource = "Final_Architecture/robots/robot_ver2";
properties.positionLimitsStatus = "Provisional software limits of +/-180 degrees";
properties.actuatorLimitsStatus = "URDF effort and velocity fields are placeholders";
properties.frameStatus = "Configured CAD-based welding TCP. Physical calibration pending.";
properties.inertiaStatus = "Imported model properties. Physical validation pending.";
bodies = robot.model.Bodies;
for k = numel(bodies):-1:1
    body = bodies{k};
    properties.bodies(k) = struct('name',string(body.Name),'mass_kg',body.Mass, ...
        'centerOfMass_m',body.CenterOfMass,'inertia_kg_m2',body.Inertia, ...
        'collisionCount',numel(body.Collisions));
end
end
