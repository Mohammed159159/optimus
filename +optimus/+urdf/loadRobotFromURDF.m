function robot = loadRobotFromURDF(urdfPath)
%LOADROBOTFROMURDF Parse a differential-drive URDF into geometry & dynamics params.
%   robot = optimus.urdf.loadRobotFromURDF(urdfPath)
%
%   Extracts wheel radius/separation/width, chassis box dims, caster, IMU,
%   camera mounts, total mass, and builds a rigidBodyTree (if Robotics
%   System Toolbox is available) so swapping the URDF automatically updates
%   the plant, controller limits, evaluator footprint, and 2D/3D plots.

    if nargin < 1 || isempty(urdfPath)
        error('optimus:urdf:MissingPath', 'URDF path must not be empty.');
    end
    urdfPath = char(urdfPath);
    if ~isfile(urdfPath)
        error('optimus:urdf:NotFound', 'URDF file not found: %s', urdfPath);
    end

    doc = xmlread(urdfPath);
    robotNode = doc.getDocumentElement();
    robotName = char(robotNode.getAttribute('name'));
    if isempty(robotName)
        robotName = 'custom_robot';
    end

    % Default fallbacks (overridden whenever present in the URDF)
    robot = struct();
    robot.name = robotName;
    robot.urdf_path = urdfPath;
    robot.wheel_radius = 0.035;
    robot.wheel_width = 0.025;
    robot.wheel_separation = 0.215;
    robot.chassis_length = 0.280;
    robot.chassis_width = 0.180;
    robot.chassis_height = 0.080;
    robot.chassis_center_x = 0.080;
    robot.caster_x = 0.180;
    robot.caster_radius = 0.015;
    robot.camera_x = 0.130;
    robot.camera_z = 0.180;
    robot.camera_pitch_rad = deg2rad(15.0);
    robot.imu_xyz = [0.0, 0.0, 0.050];
    robot.total_mass = 0.0;

    links = parseLinks(robotNode);
    joints = parseJoints(robotNode);

    % Total mass across all links
    for i = 1:numel(links)
        robot.total_mass = robot.total_mass + links(i).mass;
    end
    if robot.total_mass <= 0
        robot.total_mass = 2.8;
    end

    % Chassis geometry from base_link (or first link with a box geometry)
    chassisLink = findLink(links, {'base_link', 'chassis', 'chassis_link', 'body'});
    if ~isempty(chassisLink) && chassisLink.hasBox
        robot.chassis_length = chassisLink.boxSize(1);
        robot.chassis_width = chassisLink.boxSize(2);
        robot.chassis_height = chassisLink.boxSize(3);
        robot.chassis_center_x = chassisLink.originXYZ(1);
    else
        for i = 1:numel(links)
            if links(i).hasBox
                robot.chassis_length = links(i).boxSize(1);
                robot.chassis_width = links(i).boxSize(2);
                robot.chassis_height = links(i).boxSize(3);
                robot.chassis_center_x = links(i).originXYZ(1);
                break;
            end
        end
    end

    % Drive wheels: look for left/right wheel joints (continuous/revolute)
    leftWheelJoint = findJointByPattern(joints, {'left', 'wheel'});
    rightWheelJoint = findJointByPattern(joints, {'right', 'wheel'});
    if ~isempty(leftWheelJoint) && ~isempty(rightWheelJoint)
        robot.wheel_separation = abs(leftWheelJoint.originXYZ(2) - rightWheelJoint.originXYZ(2));
        leftLink = findLink(links, {leftWheelJoint.child});
        if ~isempty(leftLink) && leftLink.hasCylinder
            robot.wheel_radius = leftLink.cylRadius;
            robot.wheel_width = leftLink.cylLength;
        elseif leftWheelJoint.originXYZ(3) > 0.005
            % Mesh-based SolidWorks URDF: wheel axle height above ground = wheel radius
            robot.wheel_radius = leftWheelJoint.originXYZ(3);
        end
    end

    % Caster
    casterJoint = findJointByPattern(joints, {'caster'});
    if ~isempty(casterJoint)
        robot.caster_x = casterJoint.originXYZ(1);
        casterLink = findLink(links, {casterJoint.child});
        if ~isempty(casterLink) && casterLink.hasSphere
            robot.caster_radius = casterLink.sphereRadius;
        end
    end

    % IMU
    imuJoint = findJointByPattern(joints, {'imu'});
    if ~isempty(imuJoint)
        robot.imu_xyz = imuJoint.originXYZ;
    end

    % Camera
    camJoint = findJointByPattern(joints, {'camera'});
    if ~isempty(camJoint) && ~contains(lower(camJoint.name), 'optical')
        robot.camera_x = camJoint.originXYZ(1);
        % Camera height above ground: use base_footprint offset if present, else base_link is on floor
        baseJoint = findJointByPattern(joints, {'base_footprint'});
        if ~isempty(baseJoint)
            zBase = baseJoint.originXYZ(3);
        else
            zBase = 0.0;
        end
        robot.camera_z = zBase + camJoint.originXYZ(3);
        % Handle SolidWorks rotated camera mounts (e.g., rpy=[pi, -1.2566, 0] -> ~18 deg down)
        rawPitch = camJoint.originRPY(2);
        if abs(camJoint.originRPY(1)) > 2.0 && rawPitch < -0.5
            robot.camera_pitch_rad = max(0.0, (pi / 2.0) + rawPitch);
        else
            robot.camera_pitch_rad = rawPitch;
        end
    end

    % Derived outer envelope (matches optimus_description/config/robot_params.yaml)
    robot.robot_width = max(robot.wheel_separation + robot.wheel_width, robot.chassis_width);

    % Optional rigidBodyTree for Robotics System Toolbox visualization
    robot.rbt = [];
    if exist('importrobot', 'file') == 2
        try
            robot.rbt = importrobot(urdfPath, 'DataFormat', 'row');
        catch
            robot.rbt = [];
        end
    end
end

function links = parseLinks(robotNode)
    linkNodes = robotNode.getElementsByTagName('link');
    n = linkNodes.getLength();
    links = repmat(struct('name', '', 'mass', 0, ...
        'hasBox', false, 'boxSize', [0 0 0], 'originXYZ', [0 0 0], ...
        'hasCylinder', false, 'cylRadius', 0, 'cylLength', 0, ...
        'hasSphere', false, 'sphereRadius', 0), n, 1);

    for i = 0:n-1
        ln = linkNodes.item(i);
        s = links(i+1);
        s.name = char(ln.getAttribute('name'));

        inertialNodes = ln.getElementsByTagName('inertial');
        if inertialNodes.getLength() > 0
            massNodes = inertialNodes.item(0).getElementsByTagName('mass');
            if massNodes.getLength() > 0
                s.mass = str2double(char(massNodes.item(0).getAttribute('value')));
                if isnan(s.mass), s.mass = 0; end
            end
        end

        visNodes = ln.getElementsByTagName('visual');
        if visNodes.getLength() > 0
            vn = visNodes.item(0);
            origNodes = vn.getElementsByTagName('origin');
            if origNodes.getLength() > 0
                s.originXYZ = parseVec3(origNodes.item(0).getAttribute('xyz'));
            end
            geomNodes = vn.getElementsByTagName('geometry');
            if geomNodes.getLength() > 0
                gn = geomNodes.item(0);
                boxNodes = gn.getElementsByTagName('box');
                if boxNodes.getLength() > 0
                    s.hasBox = true;
                    s.boxSize = parseVec3(boxNodes.item(0).getAttribute('size'));
                end
                cylNodes = gn.getElementsByTagName('cylinder');
                if cylNodes.getLength() > 0
                    s.hasCylinder = true;
                    s.cylRadius = str2double(char(cylNodes.item(0).getAttribute('radius')));
                    s.cylLength = str2double(char(cylNodes.item(0).getAttribute('length')));
                end
                sphNodes = gn.getElementsByTagName('sphere');
                if sphNodes.getLength() > 0
                    s.hasSphere = true;
                    s.sphereRadius = str2double(char(sphNodes.item(0).getAttribute('radius')));
                end
            end
        end
        links(i+1) = s;
    end
end

function joints = parseJoints(robotNode)
    jNodes = robotNode.getElementsByTagName('joint');
    n = jNodes.getLength();
    joints = repmat(struct('name', '', 'type', '', 'parent', '', 'child', '', ...
        'originXYZ', [0 0 0], 'originRPY', [0 0 0]), n, 1);

    for i = 0:n-1
        jn = jNodes.item(i);
        s = joints(i+1);
        s.name = char(jn.getAttribute('name'));
        s.type = char(jn.getAttribute('type'));

        pNodes = jn.getElementsByTagName('parent');
        if pNodes.getLength() > 0
            s.parent = char(pNodes.item(0).getAttribute('link'));
        end
        cNodes = jn.getElementsByTagName('child');
        if cNodes.getLength() > 0
            s.child = char(cNodes.item(0).getAttribute('link'));
        end
        oNodes = jn.getElementsByTagName('origin');
        if oNodes.getLength() > 0
            s.originXYZ = parseVec3(oNodes.item(0).getAttribute('xyz'));
            s.originRPY = parseVec3(oNodes.item(0).getAttribute('rpy'));
        end
        joints(i+1) = s;
    end
end

function v = parseVec3(attr)
    str = strtrim(char(attr));
    if isempty(str)
        v = [0 0 0];
        return;
    end
    vals = sscanf(str, '%f %f %f')';
    if numel(vals) == 3
        v = vals;
    else
        v = [0 0 0];
    end
end

function lk = findLink(links, names)
    lk = [];
    for k = 1:numel(names)
        for i = 1:numel(links)
            if strcmpi(links(i).name, names{k})
                lk = links(i);
                return;
            end
        end
    end
end

function jt = findJointByPattern(joints, tokens)
    jt = [];
    for i = 1:numel(joints)
        nm = lower(joints(i).name);
        ok = true;
        for k = 1:numel(tokens)
            if ~contains(nm, lower(tokens{k}))
                ok = false;
                break;
            end
        end
        if ok
            jt = joints(i);
            return;
        end
    end
end
