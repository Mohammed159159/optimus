function modelPath = build_optimus_simscape(varargin)
%BUILD_OPTIMUS_SIMSCAPE Build 3D Simscape Multibody + Optimus Autonomy model.
%   Imports the configured URDF via smimport, builds the 3D Task 1 / Task 2
%   environment (floor, lane tapes, finish markers, obstacles), and wires
%   the complete 6-stage Optimus autonomy stack to drive the 3D robot.
%
%   Usage:
%       build_optimus_simscape()
%       build_optimus_simscape('urdf', 'path/to/robot.urdf', 'task', 2, 'open', true)
%
%   Name-Value options:
%       'urdf'  : Path to any differential-drive .urdf file
%       'task'  : 1 (single lane) | 2 (two-lane + obstacles)
%       'open'  : true/false (open Simulink model & Mechanics Explorer)

    p = inputParser;
    addParameter(p, 'urdf', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'task', [], @isnumeric);
    addParameter(p, 'open', false, @islogical);
    addParameter(p, 'model_name', 'optimus_simscape', @(x) ischar(x) || isstring(x));
    parse(p, varargin{:});
    opt = p.Results;

    cfg = default_config();
    if ~isempty(opt.urdf)
        cfg.urdf_path = char(opt.urdf);
        cfg.robot = optimus.urdf.loadRobotFromURDF(cfg.urdf_path);
    end
    if ~isempty(opt.task)
        cfg.task = opt.task;
        cfg.world = optimus.world.createWorld(cfg.task);
    end

    rootDir = fileparts(fileparts(mfilename('fullpath')));
    modelsDir = fullfile(rootDir, 'models');
    if ~isfolder(modelsDir)
        mkdir(modelsDir);
    end

    mdl = char(opt.model_name);
    modelPath = fullfile(modelsDir, [mdl '.slx']);
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end

    % Ensure base workspace params exist so blocks resolve cleanly
    assignin('base', 'sim_dt', cfg.dt);
    assignin('base', 'sim_t_end', cfg.t_end);
    assignin('base', 'sim_p', packSimParams(cfg));

    % Step 1: Create the core Simulink pipeline model first (or reuse builder)
    baseModelPath = fullfile(modelsDir, 'optimus_sim.slx');
    if ~isfile(baseModelPath)
        build_optimus_model(false);
    end

    % Copy optimus_sim.slx as our starting point so wiring & autonomy match 100%
    copyfile(baseModelPath, modelPath, 'f');
    load_system(modelPath);

    % Configure Simscape Multibody solver & Mechanics Explorer
    set_param(mdl, 'SolverType', 'Fixed-step');
    set_param(mdl, 'Solver', 'ode4');
    set_param(mdl, 'FixedStep', 'sim_dt');
    set_param(mdl, 'StartTime', '0.0');
    set_param(mdl, 'StopTime', 'sim_t_end');
    try
        if opt.open
            set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on');
        else
            set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
        end
    catch
    end

    % Ensure all autonomy MATLAB Function blocks run strictly discrete at sim_dt
    rtSf = sfroot;
    emCharts = rtSf.find('-isa', 'Stateflow.EMChart', '-and', '-regexp', 'Path', ['^' mdl '/']);
    for k = 1:numel(emCharts)
        try, emCharts(k).SampleTime = 'sim_dt'; catch, end
    end
    % Also set Sim_Clock to discrete Digital Clock behavior if possible
    try
        clkBlk = [mdl '/Sim_Clock'];
        if getSimulinkBlockHandle(clkBlk) ~= -1
            posClk = get_param(clkBlk, 'Position');
            delete_block(clkBlk);
            add_block('simulink/Sources/Digital Clock', clkBlk, ...
                'Position', posClk, 'SampleTime', 'sim_dt');
        end
    catch
    end

    % Step 2: Import URDF into a temporary Simscape model via smimport
    tmpMdl = 'optimus_urdf_tmp';
    if bdIsLoaded(tmpMdl)
        close_system(tmpMdl, 0);
    end
    fprintf('[Optimus Simscape] Importing URDF: %s\n', cfg.urdf_path);
    smimport(cfg.urdf_path, 'ModelName', tmpMdl);

    % Find the imported robot root block connected to World Frame, then delete
    % World Frame / Mechanism Configuration / Solver Configuration from tmpMdl
    tmpBlocks = find_system(tmpMdl, 'SearchDepth', 1, 'Type', 'Block');
    rootTransform = '';
    toDelete = {};
    for i = 1:numel(tmpBlocks)
        blk = tmpBlocks{i};
        if strcmp(blk, tmpMdl), continue; end
        bType = ''; bMask = '';
        bName = get_param(blk, 'Name');
        try, bType = get_param(blk, 'ReferenceBlock'); catch, end
        try, bMask = get_param(blk, 'MaskType'); catch, end
        key = lower(regexprep([bType ' ' bMask ' ' bName], '\s+', ' '));
        if contains(key, 'world frame')
            pc = get_param(blk, 'PortConnectivity');
            for k = 1:numel(pc)
                for dp = pc(k).DstBlock(:)'
                    if dp == -1, continue; end
                    dt = ''; dm = '';
                    dn = get_param(dp, 'Name');
                    try, dt = get_param(dp, 'ReferenceBlock'); catch, end
                    try, dm = get_param(dp, 'MaskType'); catch, end
                    dk = lower([dt ' ' dm ' ' dn]);
                    if ~contains(dk, 'mechanism configuration') && ~contains(dk, 'solver configuration')
                        rootTransform = dn;
                        break;
                    end
                end
                if ~isempty(rootTransform), break; end
            end
            toDelete{end+1} = blk; %#ok<AGROW>
        elseif contains(key, 'mechanism configuration') || contains(key, 'solver configuration')
            toDelete{end+1} = blk; %#ok<AGROW>
        end
    end
    for i = 1:numel(toDelete)
        lh = get_param(toDelete{i}, 'LineHandles');
        allL = [lh.LConn(:); lh.RConn(:)];
        for j = 1:numel(allL)
            if allL(j) ~= -1
                try, delete_line(allL(j)); catch, end
            end
        end
        delete_block(toDelete{i});
    end

    % Step 3: Add clean 3D_Simscape_Scene Subsystem below the autonomy pipeline
    scenePath = [mdl '/8_Simscape_3D_Scene'];
    add_block('simulink/Ports & Subsystems/Subsystem', scenePath, ...
        'Position', [1390, 475, 1650, 595], ...
        'BackgroundColor', '[0.82 0.90 1.00]');
    % Clear default inport/outport line inside new subsystem
    defLines = find_system(scenePath, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    for i = 1:numel(defLines), delete_line(defLines(i)); end
    defBlks = find_system(scenePath, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(defBlks)
        if ~strcmp(defBlks{i}, scenePath)
            delete_block(defBlks{i});
        end
    end

    % Add Inport for gt_pose = [x; y; theta; v; omega]
    add_block('simulink/Sources/In1', [scenePath '/gt_pose'], ...
        'Position', [40, 180, 75, 200]);

    % Demux x, y, theta
    add_block('simulink/Signal Routing/Demux', [scenePath '/Demux_Pose'], ...
        'Outputs', '5', 'Position', [120, 145, 128, 235]);
    add_line(scenePath, 'gt_pose/1', 'Demux_Pose/1', 'autorouting', 'smart');

    % Simulink-PS Converters (with smooth 2nd-order filtering for position/yaw)
    psCfg = {'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.02'};
    add_block('nesl_utility/Simulink-PS Converter', [scenePath '/SL2PS_X'], ...
        'Position', [200, 130, 235, 155], psCfg{:});
    add_block('nesl_utility/Simulink-PS Converter', [scenePath '/SL2PS_Y'], ...
        'Position', [200, 170, 235, 195], psCfg{:});
    add_block('nesl_utility/Simulink-PS Converter', [scenePath '/SL2PS_Yaw'], ...
        'Position', [200, 210, 235, 235], psCfg{:});
    add_line(scenePath, 'Demux_Pose/1', 'SL2PS_X/1', 'autorouting', 'smart');
    add_line(scenePath, 'Demux_Pose/2', 'SL2PS_Y/1', 'autorouting', 'smart');
    add_line(scenePath, 'Demux_Pose/3', 'SL2PS_Yaw/1', 'autorouting', 'smart');

    % World Frame, Mechanism Configuration, Solver Configuration
    add_block('sm_lib/Frames and Transforms/World Frame', [scenePath '/World'], ...
        'Position', [40, 320, 80, 360]);
    add_block('sm_lib/Utilities/Mechanism Configuration', [scenePath '/Mech_Config'], ...
        'Position', [40, 400, 80, 440], 'GravityVector', '[0 0 -9.81]');
    add_block('nesl_utility/Solver Configuration', [scenePath '/Solver_Config'], ...
        'Position', [40, 480, 80, 520]);

    add_line(scenePath, 'World/RConn1', 'Mech_Config/RConn1', 'autorouting', 'smart');
    add_line(scenePath, 'World/RConn1', 'Solver_Config/RConn1', 'autorouting', 'smart');

    % Planar Joint (X, Y, Yaw) driving the imported URDF robot across the track
    pjPath = [scenePath '/Robot_Planar_Joint'];
    add_block('sm_lib/Joints/Planar Joint', pjPath, ...
        'Position', [310, 165, 365, 240], ...
        'PxMotionActuationMode', 'InputMotion', ...
        'PyMotionActuationMode', 'InputMotion', ...
        'RzMotionActuationMode', 'InputMotion', ...
        'PxTorqueActuationMode', 'ComputedTorque', ...
        'PyTorqueActuationMode', 'ComputedTorque', ...
        'RzTorqueActuationMode', 'ComputedTorque');

    add_line(scenePath, 'World/RConn1', 'Robot_Planar_Joint/LConn1', 'autorouting', 'smart');
    add_line(scenePath, 'SL2PS_X/RConn1', 'Robot_Planar_Joint/LConn2', 'autorouting', 'smart');
    add_line(scenePath, 'SL2PS_Y/RConn1', 'Robot_Planar_Joint/LConn3', 'autorouting', 'smart');
    add_line(scenePath, 'SL2PS_Yaw/RConn1', 'Robot_Planar_Joint/LConn4', 'autorouting', 'smart');

    % Step 4: Build 3D World Environment (Floor, Tapes, Finish Markers, Obstacles)
    buildWorld3D(scenePath, cfg.world);

    % Step 5: Copy imported URDF robot tree into scenePath/Robot_URDF
    robotSub = [scenePath '/Robot_URDF'];
    add_block('simulink/Ports & Subsystems/Subsystem', robotSub, ...
        'Position', [450, 160, 590, 250], ...
        'BackgroundColor', '[0.90 0.96 0.90]');
    % Clear default blocks in robotSub
    rLines = find_system(robotSub, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    for i = 1:numel(rLines), delete_line(rLines(i)); end
    rBlks = find_system(robotSub, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(rBlks)
        if ~strcmp(rBlks{i}, robotSub), delete_block(rBlks{i}); end
    end

    % Copy all remaining physical blocks & lines natively
    Simulink.BlockDiagram.copyContentsToSubSystem(tmpMdl, robotSub);

    % Resolve any relative STL/mesh paths in File Solid blocks to absolute paths
    % so full-resolution meshes always load regardless of MATLAB working directory.
    urdfDir = fileparts(cfg.urdf_path);
    meshAll = find_system(robotSub, 'LookUnderMasks', 'all', 'Type', 'Block');
    nMeshes = 0;
    for i = 1:numel(meshAll)
        b = meshAll{i};
        try
            fn = get_param(b, 'ExtGeomFileName');
            if ~isempty(fn)
                if ~isfile(fn)
                    cand = fullfile(urdfDir, fn);
                    if isfile(cand)
                        % Normalize path
                        sInfo = dir(cand);
                        absMesh = fullfile(sInfo.folder, sInfo.name);
                        set_param(b, 'ExtGeomFileName', absMesh);
                        nMeshes = nMeshes + 1;
                    end
                else
                    nMeshes = nMeshes + 1;
                end
            end
        catch
        end
    end
    if nMeshes > 0
        fprintf('[Optimus Simscape] Loaded %d full-resolution STL/mesh File Solid blocks.\n', nMeshes);
    end

    % Guarantee zero duplicate Solver / Mechanism / World blocks inside Robot_URDF
    dupAll = find_system(robotSub, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(dupAll)
        blk = dupAll{i};
        if strcmp(blk, robotSub), continue; end
        bn = lower(regexprep(get_param(blk, 'Name'), '\s+', ' '));
        bt = ''; try, bt = lower(regexprep(get_param(blk, 'ReferenceBlock'), '\s+', ' ')); catch, end
        if contains(bn, 'solver configuration') || contains(bt, 'solver configuration') || ...
           contains(bn, 'mechanism configuration') || contains(bt, 'mechanism configuration') || ...
           strcmp(bn, 'world') || contains(bt, 'world frame')
            lh = get_param(blk, 'LineHandles');
            allL = [lh.LConn(:); lh.RConn(:)];
            for j = 1:numel(allL)
                if allL(j) ~= -1
                    try, delete_line(allL(j)); catch, end
                end
            end
            try, delete_block(blk); catch, end
        end
    end

    % Expose base frame connection port on Robot_URDF
    pmPort = [robotSub '/Base_Frame'];
    add_block('nesl_utility/Connection Port', pmPort, 'Position', [40, 120, 70, 145], 'Side', 'Left');
    attached = false;
    if ~isempty(rootTransform)
        try
            add_line(robotSub, 'Base_Frame/RConn1', [rootTransform '/LConn1'], 'autorouting', 'smart');
            attached = true;
        catch
        end
    end
    if ~attached
        rAll = find_system(robotSub, 'SearchDepth', 1, 'Type', 'Block');
        for i = 1:numel(rAll)
            bn = get_param(rAll{i}, 'Name');
            if ~strcmp(rAll{i}, robotSub) && ~strcmp(bn, 'Base_Frame')
                try
                    add_line(robotSub, 'Base_Frame/RConn1', [bn '/LConn1'], 'autorouting', 'smart');
                    attached = true;
                    break;
                catch
                end
            end
        end
    end
    if ~attached
        warning('optimus:simscape:UnattachedURDF', 'Could not auto-attach Base_Frame inside Robot_URDF.');
    end

    % Connect Planar Joint follower port to Robot_URDF Base_Frame
    add_line(scenePath, 'Robot_Planar_Joint/RConn1', 'Robot_URDF/LConn1', 'autorouting', 'smart');

    % Step 6: Wire spinning drive wheels (left/right_wheel_joint) if present in URDF
    wireSpinningWheels(scenePath, robotSub, cfg.robot);

    % Step 7: Upgrade 1_Plant_Sensors with first-order DC motor/inertia lag
    try
        rtSf2 = sfroot;
        pChart = rtSf2.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/1_Plant_Sensors']);
        if ~isempty(pChart)
            pChart.Script = sprintf([ ...
                'function [sensor_meas, gt_pose] = plant_sensors(cmd_vel, sim_p)\n' ...
                '%% URDF-driven diff-drive plant with 1st-order DC motor/inertia lag.\n' ...
                'persistent x y th v_act om_act tick\n' ...
                'if isempty(x)\n' ...
                '    x = 0.0; y = 0.0; th = 0.0; v_act = 0.0; om_act = 0.0; tick = 0;\n' ...
                'end\n' ...
                'dt = sim_p.dt;\n' ...
                'tau_m = 0.05; %% 50 ms motor/chassis lag\n' ...
                'alpha = min(dt / (tau_m + dt), 1.0);\n' ...
                'v_act  = v_act  + alpha * (cmd_vel(1) - v_act);\n' ...
                'om_act = om_act + alpha * (cmd_vel(2) - om_act);\n' ...
                'th_mid = th + 0.5 * om_act * dt;\n' ...
                'x = x + v_act * cos(th_mid) * dt;\n' ...
                'y = y + v_act * sin(th_mid) * dt;\n' ...
                'th = atan2(sin(th + om_act * dt), cos(th + om_act * dt));\n' ...
                'tick = tick + 1;\n' ...
                'n1 = sin(double(tick) * 1.37) * sim_p.wheel_vx_noise;\n' ...
                'n2 = cos(double(tick) * 2.13) * sim_p.imu_om_noise;\n' ...
                'sensor_meas = [v_act + n1; om_act + sim_p.imu_bias + n2; x; y; th];\n' ...
                'gt_pose = [x; y; th; v_act; om_act];\n' ...
                'end\n']);
        end
    catch
    end

    % Connect gt_pose from 1_Plant_Sensors into 8_Simscape_3D_Scene
    add_line(mdl, '1_Plant_Sensors/2', '8_Simscape_3D_Scene/1', 'autorouting', 'smart');

    % Close temp model without saving
    close_system(tmpMdl, 0);

    % Title annotation update
    set_param(mdl, 'ZoomFactor', 'FitSystem');
    save_system(mdl, modelPath);
    fprintf('[Optimus Simscape] Built 3D Simscape model: %s\n', modelPath);

    if opt.open
        open_system(modelPath);
    end
end

%% =========================================================================
%  Build 3D World Environment (Floor, Tapes, Finish Markers, Obstacles)
%  =========================================================================
function buildWorld3D(scenePath, world)
    wEnv = [scenePath '/World_3D_Track'];
    add_block('simulink/Ports & Subsystems/Subsystem', wEnv, ...
        'Position', [180, 390, 350, 490], ...
        'BackgroundColor', '[0.96 0.94 0.86]');
    % Clear default
    dl = find_system(wEnv, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    for i = 1:numel(dl), delete_line(dl(i)); end
    db = find_system(wEnv, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(db)
        if ~strcmp(db{i}, wEnv), delete_block(db{i}); end
    end

    add_block('nesl_utility/Connection Port', [wEnv '/W'], ...
        'Position', [30, 120, 60, 145], 'Side', 'Left');

    % 1. Ground Floor Plane (top surface at z = 0)
    addBrick(wEnv, 'Ground_Floor', [12.0, 4.0, 0.02], [5.0, 0.2, -0.01], [0.85 0.85 0.83], 80);

    yIdx = 160;
    % 2. Outer lane tapes (black)
    for k = 1:numel(world.outer_tapes_y)
        ty = world.outer_tapes_y(k);
        addBrick(wEnv, sprintf('Tape_Outer_%d', k), ...
            [world.tape_x_max - world.tape_x_min, world.tape_width, 0.002], ...
            [0.5 * (world.tape_x_min + world.tape_x_max), ty, 0.001], ...
            [0.05 0.05 0.05], yIdx);
        yIdx = yIdx + 70;
    end

    % 3. Center dividing tape (Task 2)
    for k = 1:numel(world.center_tapes_y)
        ty = world.center_tapes_y(k);
        addBrick(wEnv, sprintf('Tape_Center_%d', k), ...
            [world.tape_x_max - world.tape_x_min, world.tape_width, 0.002], ...
            [0.5 * (world.tape_x_min + world.tape_x_max), ty, 0.001], ...
            [0.05 0.05 0.05], yIdx);
        yIdx = yIdx + 70;
    end

    % 4. Green finish markers at x = 10.0 m
    yFin = [min(world.outer_tapes_y) - 0.15, max(world.outer_tapes_y) + 0.15];
    for k = 1:2
        addCylinder(wEnv, sprintf('Finish_Marker_%d', k), 0.03, 0.16, ...
            [world.finish_x, yFin(k), 0.08], [0.10 0.80 0.25], yIdx);
        yIdx = yIdx + 70;
    end

    % 5. Task 2 Obstacles (exact SDF box geometry)
    obsColors = {[0.72 0.54 0.34], [0.22 0.24 0.28], [0.75 0.25 0.20], [0.25 0.45 0.75]};
    for i = 1:numel(world.obstacles)
        o = world.obstacles(i);
        col = obsColors{mod(i-1, numel(obsColors)) + 1};
        addBrick(wEnv, sprintf('Obstacle_%d', o.id), ...
            [o.length, o.width, o.height], ...
            [o.x, o.y, 0.5 * o.height], col, yIdx);
        yIdx = yIdx + 70;
    end

    add_line(scenePath, 'World/RConn1', 'World_3D_Track/LConn1', 'autorouting', 'smart');
end

function addBrick(parent, name, dims, posXYZ, rgb, yPos)
    tfName = ['TF_' name];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [parent '/' tfName], ...
        'Position', [150, yPos, 210, yPos+40], ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str(posXYZ));
    add_block('sm_lib/Body Elements/Brick Solid', [parent '/' name], ...
        'Position', [270, yPos, 330, yPos+40], ...
        'BrickDimensions', mat2str(dims), ...
        'GraphicDiffuseColor', mat2str(rgb), ...
        'GraphicSpecularColor', '[0.2 0.2 0.2]');
    add_line(parent, 'W/RConn1', [tfName '/LConn1'], 'autorouting', 'smart');
    add_line(parent, [tfName '/RConn1'], [name '/RConn1'], 'autorouting', 'smart');
end

function addCylinder(parent, name, radius, len, posXYZ, rgb, yPos)
    tfName = ['TF_' name];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', [parent '/' tfName], ...
        'Position', [150, yPos, 210, yPos+40], ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str(posXYZ));
    add_block('sm_lib/Body Elements/Cylindrical Solid', [parent '/' name], ...
        'Position', [270, yPos, 330, yPos+40], ...
        'CylinderRadius', num2str(radius), ...
        'CylinderLength', num2str(len), ...
        'GraphicDiffuseColor', mat2str(rgb));
    add_line(parent, 'W/RConn1', [tfName '/LConn1'], 'autorouting', 'smart');
    add_line(parent, [tfName '/RConn1'], [name '/RConn1'], 'autorouting', 'smart');
end

function wireSpinningWheels(scenePath, robotSub, robot)
%WIRESPINNINGWHEELS Drive imported left/right wheel revolute joints from (v, omega).
%   If the swapped URDF uses different joint names, skips gracefully.

    jAll = find_system(robotSub, 'LookUnderMasks', 'all', 'Type', 'Block');
    leftJ = ''; rightJ = '';
    for i = 1:numel(jAll)
        b = jAll{i};
        bt = '';
        try, bt = get_param(b, 'ReferenceBlock'); catch, end
        bn = lower(get_param(b, 'Name'));
        if contains(bt, 'Revolute Joint')
            if isempty(leftJ) && contains(bn, 'left') && contains(bn, 'wheel')
                leftJ = b;
            elseif isempty(rightJ) && contains(bn, 'right') && contains(bn, 'wheel')
                rightJ = b;
            end
        end
    end
    if isempty(leftJ) || isempty(rightJ)
        return;
    end

    % Differential-drive wheel angle integrator inside scenePath
    wheelBlk = [scenePath '/Wheel_Angle_Integrator'];
    add_block('simulink/User-Defined Functions/MATLAB Function', wheelBlk, ...
        'Position', [195, 290, 315, 355], ...
        'BackgroundColor', '[0.93 0.90 1.00]');
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', wheelBlk);
    ch.SampleTime = 'sim_dt';
    ch.Script = sprintf([ ...
        'function [th_L, th_R] = wheel_angles(v, om, sim_p)\n' ...
        'persistent aL aR\n' ...
        'if isempty(aL), aL = 0.0; aR = 0.0; end\n' ...
        'r = max(sim_p.wheel_radius, 0.005);\n' ...
        'W = sim_p.wheel_separation;\n' ...
        'wL = (v - 0.5 * W * om) / r;\n' ...
        'wR = (v + 0.5 * W * om) / r;\n' ...
        'aL = aL + wL * sim_p.dt;\n' ...
        'aR = aR + wR * sim_p.dt;\n' ...
        'th_L = aL; th_R = aR;\n' ...
        'end\n']);
    data = ch.find('-isa', 'Stateflow.Data');
    for j = 1:numel(data)
        if strcmp(data(j).Name, 'sim_p')
            data(j).Scope = 'Parameter';
            data(j).Tunable = true;
        end
    end

    psCfg = {'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.02'};
    add_block('nesl_utility/Simulink-PS Converter', [scenePath '/SL2PS_WheelL'], ...
        'Position', [350, 290, 385, 315], psCfg{:});
    add_block('nesl_utility/Simulink-PS Converter', [scenePath '/SL2PS_WheelR'], ...
        'Position', [350, 325, 385, 350], psCfg{:});

    add_line(scenePath, 'Demux_Pose/4', 'Wheel_Angle_Integrator/1', 'autorouting', 'smart');
    add_line(scenePath, 'Demux_Pose/5', 'Wheel_Angle_Integrator/2', 'autorouting', 'smart');
    add_line(scenePath, 'Wheel_Angle_Integrator/1', 'SL2PS_WheelL/1', 'autorouting', 'smart');
    add_line(scenePath, 'Wheel_Angle_Integrator/2', 'SL2PS_WheelR/1', 'autorouting', 'smart');

    % Configure imported wheel revolute joints for input motion
    try
        set_param(leftJ, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque');
        set_param(rightJ, 'MotionActuationMode', 'InputMotion', 'TorqueActuationMode', 'ComputedTorque');
        add_block('nesl_utility/Connection Port', [robotSub '/WheelL_In'], 'Position', [40, 210, 70, 235], 'Side', 'Left');
        add_block('nesl_utility/Connection Port', [robotSub '/WheelR_In'], 'Position', [40, 260, 70, 285], 'Side', 'Left');
        lName = get_param(leftJ, 'Name');
        rName = get_param(rightJ, 'Name');
        add_line(robotSub, 'WheelL_In/RConn1', [lName '/LConn2'], 'autorouting', 'smart');
        add_line(robotSub, 'WheelR_In/RConn1', [rName '/LConn2'], 'autorouting', 'smart');
        add_line(scenePath, 'SL2PS_WheelL/RConn1', 'Robot_URDF/LConn2', 'autorouting', 'smart');
        add_line(scenePath, 'SL2PS_WheelR/RConn1', 'Robot_URDF/LConn3', 'autorouting', 'smart');
        fprintf('[Optimus Simscape] Wired spinning drive wheels: %s, %s (r=%.3f m, W=%.3f m)\n', ...
            lName, rName, robot.wheel_radius, robot.wheel_separation);
    catch ME
        warning('optimus:simscape:WheelWireFailed', 'Skipping wheel actuation: %s', ME.message);
    end
end

function s = portHandleToStr(ph)
    pType = get_param(ph, 'PortType');
    pNum = get_param(ph, 'PortNumber');
    switch lower(pType)
        case 'connection'
            % Determine LConn vs RConn from block PortHandles
            bh = get_param(ph, 'Parent');
            h = get_param(bh, 'PortHandles');
            li = find(h.LConn == ph, 1);
            if ~isempty(li)
                s = sprintf('LConn%d', li);
            else
                ri = find(h.RConn == ph, 1);
                s = sprintf('RConn%d', ri);
            end
        otherwise
            s = num2str(pNum);
    end
end

function p = packSimParams(cfg)
    obsMat = zeros(4, 7);
    for i = 1:min(4, numel(cfg.world.obstacles))
        o = cfg.world.obstacles(i);
        obsMat(i, :) = [o.id, o.x, o.y, o.length, o.width, o.lane_id, 1];
    end
    outerTapes = zeros(1, 2);
    for i = 1:min(2, numel(cfg.world.outer_tapes_y))
        outerTapes(i) = cfg.world.outer_tapes_y(i);
    end
    centerTape = 0; hasCenterTape = 0;
    if ~isempty(cfg.world.center_tapes_y)
        centerTape = cfg.world.center_tapes_y(1);
        hasCenterTape = 1;
    end
    estMode = double(strcmpi(cfg.estimator_type, 'ekf_rl'));
    if strcmpi(cfg.planner_algo, 'quintic_spline')
        planAlgo = 2;
    elseif strcmpi(cfg.planner_algo, 'cubic_spline')
        planAlgo = 1;
    else
        planAlgo = 0;
    end
    ctrlMode = double(strcmpi(cfg.controller_type, 'pure_pursuit'));
    useGtOdom = double(strcmpi(cfg.odom_source, 'ground_truth'));
    footChassis = double(strcmpi(cfg.eval.footprint_mode, 'chassis'));

    p = struct('dt',cfg.dt,'task',double(cfg.task),'auto_start',double(cfg.auto_start), ...
        'start_time_s',cfg.start_time_s,'estop_active',double(cfg.estop_active), ...
        'use_teleop',double(cfg.use_teleop),'teleop_v',cfg.teleop_v,'teleop_omega',cfg.teleop_omega, ...
        'wheel_radius',cfg.robot.wheel_radius,'wheel_separation',cfg.robot.wheel_separation, ...
        'wheel_width',cfg.robot.wheel_width,'chassis_length',cfg.robot.chassis_length, ...
        'chassis_width',cfg.robot.chassis_width,'chassis_center_x',cfg.robot.chassis_center_x, ...
        'caster_x',cfg.robot.caster_x,'caster_radius',cfg.robot.caster_radius, ...
        'robot_width',cfg.robot.robot_width,'num_lanes',double(cfg.world.num_lanes), ...
        'lane_width',cfg.world.lane_width,'tape_width',cfg.world.tape_width, ...
        'tape_x_max',cfg.world.tape_x_max,'finish_x',cfg.world.finish_x, ...
        'outer_tapes_y',outerTapes,'center_tape_y',centerTape,'has_center_tape',hasCenterTape, ...
        'num_obs',double(numel(cfg.world.obstacles)),'obs_mat',obsMat, ...
        'est_mode',estMode,'use_gt_odom',useGtOdom,'wheel_vx_noise',cfg.sensors.wheel_vx_noise_std, ...
        'imu_om_noise',cfg.sensors.imu_omega_noise_std,'imu_bias',cfg.sensors.imu_gyro_bias, ...
        'cam_range',cfg.sensors.camera_range_max,'cam_fov_rad',deg2rad(cfg.sensors.camera_fov_deg), ...
        'q_x',cfg.estimation.q_x,'q_y',cfg.estimation.q_y,'q_th',cfg.estimation.q_theta, ...
        'q_vx',cfg.estimation.q_vx,'q_vy',cfg.estimation.q_vy,'q_om',cfg.estimation.q_omega, ...
        'r_vx',cfg.estimation.fallback_wheel_vx_var,'r_vy',cfg.estimation.fallback_wheel_vy_var, ...
        'r_om',cfg.estimation.fallback_imu_omega_var,'plan_algo',planAlgo, ...
        'target_speed',cfg.planning.target_speed,'track_length_m',cfg.planning.track_length_m, ...
        'finish_arm_x',cfg.planning.finish_arm_x,'finish_overshoot_x',cfg.planning.finish_overshoot_x, ...
        'finish_tape_lost_frames',double(cfg.planning.finish_tape_lost_frames), ...
        'tape_end_rollout_m',cfg.planning.tape_end_rollout_m,'switch_time_s',cfg.planning.switch_time_s, ...
        'switch_len_min',cfg.planning.switch_length_min_m,'switch_len_max',cfg.planning.switch_length_max_m, ...
        'trigger_margin_m',cfg.planning.trigger_margin_m,'clear_behind_m',cfg.planning.clearance_behind_m, ...
        'clear_ahead_m',cfg.planning.clearance_ahead_m,'pass_clear_m',cfg.planning.pass_clearance_margin_m, ...
        'sw_lat_tol',cfg.planning.switch_lateral_tol_m,'sw_hdg_tol',cfg.planning.switch_heading_tol_rad, ...
        'sw_fb_extra',cfg.planning.switch_fallback_extra_m,'horizon_m',cfg.planning.horizon_m, ...
        'ds_m',cfg.planning.ds_m,'finish_horizon_m',cfg.planning.finish_horizon_m, ...
        'default_sw_len',cfg.planning.default_switch_length_m,'ctrl_mode',ctrlMode, ...
        'v_max',cfg.control.v_max,'omega_max',cfg.control.omega_max, ...
        'a_max',cfg.control.a_max,'alpha_max',cfg.control.alpha_max, ...
        'v_deadband',cfg.control.v_deadband,'pid_ky',cfg.control.pid_ky, ...
        'pid_kpsi',cfg.control.pid_kpsi,'pid_ki',cfg.control.pid_ki, ...
        'pid_int_lim',cfg.control.pid_integral_limit,'pid_ff',double(cfg.control.pid_use_feedforward), ...
        'pp_ld_min',cfg.control.pp_lookahead_min,'pp_ld_max',cfg.control.pp_lookahead_max, ...
        'pp_ld_gain',cfg.control.pp_lookahead_gain,'foot_chassis',footChassis, ...
        'tape_clear_thr',cfg.eval.tape_clear_threshold_m,'tape_clear_ticks',double(cfg.eval.tape_clear_ticks), ...
        'obs_clear_thr',cfg.eval.obstacle_clear_threshold_m,'obs_clear_ticks',double(cfg.eval.obstacle_clear_ticks), ...
        'motion_start_x',cfg.eval.motion_start_x);
end
