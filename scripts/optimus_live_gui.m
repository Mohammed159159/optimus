function fig = optimus_live_gui()
%OPTIMUS_LIVE_GUI Interactive live simulation dashboard with controller picker,
%   live onboard RGB-D camera processing, drawn planned path, and 3D Simscape launch.
%
%   Usage:
%       startup
%       optimus_live_gui

    cfg = default_config();
    stopFlag = false;
    pollTimer = [];
    activeMdl = '';
    liveState = struct();

    fig = uifigure('Name', 'Optimus Live Autonomy Dashboard', ...
                   'Color', [0.96 0.97 0.98], ...
                   'Position', [80 60 1320 760], ...
                   'CloseRequestFcn', @onCloseFig);

    mainGrid = uigridlayout(fig, [1 2]);
    mainGrid.ColumnWidth = {265, '1x'};
    mainGrid.Padding = [10 10 10 10];
    mainGrid.ColumnSpacing = 12;

    %% ======================= LEFT CONTROL PANEL ==========================
    ctrlPanel = uipanel(mainGrid, 'Title', 'Controls & Telemetry', ...
                        'FontWeight', 'bold', 'BackgroundColor', 'w');
    cg = uigridlayout(ctrlPanel, [18 2]);
    cg.ColumnWidth = {95, '1x'};
    cg.RowHeight = {28, 28, 28, 28, 28, 28, 12, 38, 34, 34, 12, 24, 24, 24, 24, 24, 24, '1x'};
    cg.Padding = [10 10 10 10];
    cg.RowSpacing = 6;

    % Dropdowns
    uilabel(cg, 'Text', 'Task:', 'HorizontalAlignment', 'right');
    ddTask = uidropdown(cg, 'Items', {'Task 2 (Obstacles)', 'Task 1 (Single Lane)'}, ...
                        'ItemsData', [2, 1], 'Value', 2);

    uilabel(cg, 'Text', 'Controller:', 'HorizontalAlignment', 'right');
    ddCtrl = uidropdown(cg, 'Items', {'Pure Pursuit', 'PID + Curvature FF'}, ...
                        'ItemsData', {'pure_pursuit', 'pid'}, 'Value', 'pure_pursuit');

    uilabel(cg, 'Text', 'Planner:', 'HorizontalAlignment', 'right');
    ddPlan = uidropdown(cg, 'Items', {'Quintic Spline', 'Cubic Spline', 'Step Offset'}, ...
                        'ItemsData', {'quintic_spline', 'cubic_spline', 'step_offset'}, ...
                        'Value', 'quintic_spline');

    uilabel(cg, 'Text', 'Profile:', 'HorizontalAlignment', 'right');
    ddProf = uidropdown(cg, 'Items', {'safe (0.6 m/s)', 'fast (1.0 m/s)', 'turbo (1.3 m/s)'}, ...
                        'ItemsData', {'safe', 'fast', 'turbo'}, 'Value', 'fast');

    uilabel(cg, 'Text', 'Estimator:', 'HorizontalAlignment', 'right');
    ddEst = uidropdown(cg, 'Items', {'EKF (Wheel + IMU)', 'Wheel Only'}, ...
                       'ItemsData', {'ekf_rl', 'wheel_only'}, 'Value', 'ekf_rl');

    btnUrdf = uibutton(cg, 'Text', 'Load URDF...', 'ButtonPushedFcn', @onPickUrdf);
    btnUrdf.Layout.Column = [1 2];

    % Spacer
    sp1 = uilabel(cg, 'Text', ''); sp1.Layout.Column = [1 2];

    % Single Launch + Stop + Reset & Close All buttons
    btnRun = uibutton(cg, 'Text', 'Launch 3D + Live GUI', ...
        'BackgroundColor', [0.16 0.56 0.30], 'FontColor', 'w', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @onRun);
    btnRun.Layout.Column = [1 2];

    btnStop = uibutton(cg, 'Text', 'Stop', ...
        'BackgroundColor', [0.78 0.24 0.22], 'FontColor', 'w', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @onStop);
    btnStop.Layout.Column = [1 2];

    btnReset = uibutton(cg, 'Text', 'Reset & Close All Tabs', ...
        'BackgroundColor', [0.55 0.42 0.14], 'FontColor', 'w', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @onReset);
    btnReset.Layout.Column = [1 2];

    % Spacer row 11
    sp2 = uilabel(cg, 'Text', 'Live Telemetry', 'FontWeight', 'bold');
    sp2.Layout.Column = [1 2];

    lblRobot = uilabel(cg, 'Text', sprintf('URDF: %s (%.2f m)', cfg.robot.name, cfg.robot.robot_width));
    lblRobot.Layout.Column = [1 2];
    lblFsm = uilabel(cg, 'Text', 'State: READY', 'FontWeight', 'bold', 'FontColor', [0.15 0.35 0.70]);
    lblFsm.Layout.Column = [1 2];
    lblPose = uilabel(cg, 'Text', 'Pose: x=0.00, y=0.00 m');
    lblPose.Layout.Column = [1 2];
    lblVel = uilabel(cg, 'Text', 'Cmd: v=0.00 m/s, w=0.00 rad/s');
    lblVel.Layout.Column = [1 2];
    lblObs = uilabel(cg, 'Text', 'Camera: CLEAR | tape=0 px');
    lblObs.Layout.Column = [1 2];
    lblScore = uilabel(cg, 'Text', 'Touches: 0 | Collisions: 0');
    lblScore.Layout.Column = [1 2];

    %% ======================= RIGHT VISUAL PANEL ==========================
    visGrid = uigridlayout(mainGrid, [2 2]);
    visGrid.RowHeight = {'1.15x', '1x'};
    visGrid.ColumnWidth = {'1x', '1x'};
    visGrid.Padding = [0 0 0 0];
    visGrid.RowSpacing = 10;
    visGrid.ColumnSpacing = 10;

    % Top: Wide 2D Track & Drawn Path
    axTrack = uiaxes(visGrid);
    axTrack.Layout.Row = 1;
    axTrack.Layout.Column = [1 2];
    title(axTrack, 'Live 2D Track — Drawn Planned Path (Gold), Executed Trail (Blue), EKF (Red)');
    xlabel(axTrack, 'x [m]'); ylabel(axTrack, 'y [m]');
    grid(axTrack, 'on'); axis(axTrack, 'equal');

    % Bottom-Left: Live RGB Camera + Pixel Detection
    axRgb = uiaxes(visGrid);
    axRgb.Layout.Row = 2;
    axRgb.Layout.Column = 1;
    title(axRgb, 'Live RGB Camera (Lane Mask + Obstacle BBox)');
    axis(axRgb, 'off');

    % Bottom-Right: Live Depth Camera
    axDepth = uiaxes(visGrid);
    axDepth.Layout.Row = 2;
    axDepth.Layout.Column = 2;
    title(axDepth, 'Live Depth Camera [m]');
    axis(axDepth, 'off');

    stateNames = {'IDLE','READY','STOPPED','ERROR','FOLLOW_RIGHT', ...
                  'SWITCH_LEFT','FOLLOW_LEFT','SWITCH_RIGHT','FINISH'};

    %% Pre-draw initial scene
    drawScenePreview();

    %% ========================= CALLBACKS =================================
    function onPickUrdf(~, ~)
        [f, p] = uigetfile({'*.urdf', 'URDF Robot Files (*.urdf)'}, 'Select Robot URDF');
        if isequal(f, 0), return; end
        newPath = fullfile(p, f);
        try
            cfg.robot = optimus.urdf.loadRobotFromURDF(newPath);
            cfg.urdf_path = newPath;
            lblRobot.Text = sprintf('URDF: %s (%.2f m)', cfg.robot.name, cfg.robot.robot_width);
            drawScenePreview();
        catch ME
            uialert(fig, ME.message, 'URDF Load Error');
        end
    end

    function onCloseFig(~, ~)
        cleanupLiveTimer(true);
        if isvalid(fig), delete(fig); end
    end

    function cleanupLiveTimer(stopSim)
        if ~isempty(pollTimer) && isvalid(pollTimer)
            try
                stop(pollTimer);
            catch
            end
            try
                delete(pollTimer);
            catch
            end
        end
        pollTimer = [];
        if stopSim && ~isempty(activeMdl) && bdIsLoaded(activeMdl)
            try
                set_param(activeMdl, 'SimulationCommand', 'stop');
            catch
            end
        end
    end

    function onStop(~, ~)
        stopFlag = true;
        cleanupLiveTimer(true);
        if isvalid(fig), btnRun.Enable = 'on'; end
    end

    function onReset(~, ~)
        stopFlag = true;
        cleanupLiveTimer(true);
        btnRun.Enable = 'on';

        % Close all loaded Simulink / Simscape models & Mechanics Explorer tabs
        for mName = {'full_car_simscape', 'optimus_simscape_v2', 'optimus_simscape', 'optimus_sim'}
            m = mName{1};
            if bdIsLoaded(m)
                try
                    set_param(m, 'SimulationCommand', 'stop');
                catch
                end
                try
                    close_system(m, 0);
                catch
                end
            end
        end
        activeMdl = '';

        % Close all other open figure tabs (keep this dashboard open)
        allFigs = findall(groot, 'Type', 'figure');
        for i = 1:numel(allFigs)
            if allFigs(i) ~= fig
                try
                    delete(allFigs(i));
                catch
                end
            end
        end

        % Clear telemetry & redraw clean track + initial camera/path preview
        lblFsm.Text   = 'State: READY (t=0.0 s)';
        lblPose.Text  = 'Pose: x=0.00, y=0.00 m';
        lblVel.Text   = 'Cmd: v=0.00 m/s, w=0.00 rad/s';
        lblObs.Text   = 'Camera: CLEAR | tape=0 px';
        lblScore.Text = 'Touches: 0 | Collisions: 0';
        drawScenePreview();
    end

    function c = getActiveCfg()
        c = default_config();
        c.urdf_path = cfg.urdf_path;
        c.robot = cfg.robot;
        c.task = ddTask.Value;
        c.world = optimus.world.createWorld(c.task);
        c.controller_type = ddCtrl.Value;
        c.planner_algo = ddPlan.Value;
        c.estimator_type = ddEst.Value;
        c.speed_profile = ddProf.Value;
        switch lower(c.speed_profile)
            case 'safe'
                c.control.v_max = 0.6; c.control.omega_max = 2.0;
                c.control.a_max = 1.0; c.control.alpha_max = 4.0;
                c.planning.target_speed = 0.6;
            case 'fast'
                c.control.v_max = 1.0; c.control.omega_max = 2.5;
                c.control.a_max = 1.5; c.control.alpha_max = 5.0;
                c.planning.target_speed = 1.0;
            case 'turbo'
                c.control.v_max = 1.4; c.control.omega_max = 3.0;
                c.control.a_max = 2.0; c.control.alpha_max = 6.0;
                c.planning.target_speed = 1.3;
        end
    end

    function drawScenePreview()
        c = getActiveCfg();
        w = c.world;
        cla(axTrack); hold(axTrack, 'on');
        for k = 1:numel(w.outer_tapes_y)
            plot(axTrack, [w.tape_x_min, w.tape_x_max], [w.outer_tapes_y(k), w.outer_tapes_y(k)], ...
                 'k-', 'LineWidth', 2.2);
        end
        for k = 1:numel(w.center_tapes_y)
            plot(axTrack, [w.tape_x_min, w.tape_x_max], [w.center_tapes_y(k), w.center_tapes_y(k)], ...
                 'k--', 'LineWidth', 1.4);
        end
        xline(axTrack, w.finish_x, 'g--', 'LineWidth', 1.8);
        for i = 1:numel(w.obstacles)
            o = w.obstacles(i);
            rectangle(axTrack, 'Position', [o.x - 0.5*o.length, o.y - 0.5*o.width, o.length, o.width], ...
                      'FaceColor', [0.75 0.52 0.32], 'EdgeColor', 'k', 'LineWidth', 1.2);
        end
        xlim(axTrack, [-0.6, 10.8]); ylim(axTrack, [-0.55, 0.95]);
        [rgb, depth, ~] = optimus.perception.cameraRenderAndDetect([0 0 0], c.robot, w);
        image(axRgb, rgb); axis(axRgb, 'image'); axis(axRgb, 'off');
        imagesc(axDepth, depth, [0 4.5]); axis(axDepth, 'image'); axis(axDepth, 'off');
        colormap(axDepth, turbo);
    end

    function onRun(~, ~)
        stopFlag = false;
        cleanupLiveTimer(true);
        btnRun.Enable = 'off';
        c = getActiveCfg();
        w = c.world;

        % Setup static track elements once
        drawScenePreview();
        hold(axTrack, 'on');
        hFov   = patch(axTrack, [0 0 0], [0 0 0], [0.2 0.7 1.0], 'FaceAlpha', 0.14, 'EdgeColor', [0.1 0.5 0.9]);
        hPlan  = plot(axTrack, NaN, NaN, '-', 'Color', [0.95 0.58 0.05], 'LineWidth', 2.8, 'DisplayName', 'Live Planned Path');
        hGt    = plot(axTrack, 0, 0, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Executed Path');
        hEst   = plot(axTrack, 0, 0, 'r--', 'LineWidth', 1.3, 'DisplayName', 'EKF Estimate');
        hRobot = patch(axTrack, [0 0 0 0], [0 0 0 0], [0.15 0.40 0.78], 'FaceAlpha', 0.85, 'EdgeColor', 'k');
        legend(axTrack, [hPlan, hGt, hEst], 'Location', 'northwest');

        % Dynamic RGB-D images
        hImgRgb = image(axRgb, zeros(72, 96, 3));
        axis(axRgb, 'image'); axis(axRgb, 'off'); hold(axRgb, 'on');
        hBbox = rectangle(axRgb, 'Position', [1 1 1 1], 'EdgeColor', 'g', 'LineWidth', 1.8, 'Visible', 'off');
        hCent = plot(axRgb, NaN, NaN, 'r+', 'MarkerSize', 10, 'LineWidth', 1.8);
        hImgDepth = imagesc(axDepth, zeros(72, 96), [0 4.5]);
        axis(axDepth, 'image'); axis(axDepth, 'off'); colormap(axDepth, turbo);

        % Try launching 3D Simscape + live GUI polling in sync!
        rootDir = fileparts(fileparts(mfilename('fullpath')));
        fcPath = fullfile(rootDir, 'models', 'full_car_simscape.slx');
        v2Path = fullfile(rootDir, 'models', 'optimus_simscape_v2.slx');
        v1Path = fullfile(rootDir, 'models', 'optimus_simscape.slx');
        if isfile(fcPath)
            activeMdl = 'full_car_simscape';
            mdlPath = fcPath;
        elseif isfile(v2Path)
            activeMdl = 'optimus_simscape_v2';
            mdlPath = v2Path;
        elseif isfile(v1Path)
            activeMdl = 'optimus_simscape';
            mdlPath = v1Path;
        else
            activeMdl = 'full_car_simscape';
            mdlPath = build_optimus_simscape('urdf', c.urdf_path, 'task', c.task, ...
                'open', false, 'model_name', activeMdl);
        end

        % Push selected GUI config (controller, planner, estimator, profile, URDF) to base workspace
        assignin('base', 'sim_dt', c.dt);
        assignin('base', 'sim_t_end', c.t_end);
        assignin('base', 'sim_p', packLiveParams(c));

        try
            if ~bdIsLoaded(activeMdl)
                load_system(mdlPath);
            end
            set_param(activeMdl, 'SimMechanicsOpenEditorOnUpdate', 'on');
            set_param(activeMdl, 'StopTime', num2str(c.t_end));
            % Pace simulation to real-time 1x so 3D Mechanics Explorer & GUI update live together
            try
                set_param(activeMdl, 'EnablePacing', 'on', 'PacingRate', '1.0');
            catch
            end
            set_param(activeMdl, 'SimulationCommand', 'start');

            liveState = struct('cfg', c, 'w', w, 'gtHist', zeros(0, 2), 'estHist', zeros(0, 2), ...
                'hGt', hGt, 'hEst', hEst, 'hPlan', hPlan, 'hRobot', hRobot, 'hFov', hFov, ...
                'hImgRgb', hImgRgb, 'hImgDepth', hImgDepth, 'hBbox', hBbox, 'hCent', hCent);

            lblFsm.Text = 'State: RUNNING 3D SIMSCAPE';
            pollTimer = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.08, ...
                'BusyMode', 'drop', 'TimerFcn', @onPollSimscape);
            start(pollTimer);
        catch ME
            warning('optimus:gui:SimscapeFallback', 'Simscape live start failed (%s).', ME.message);
            lblFsm.Text = 'State: FALLBACK ERROR';
            btnRun.Enable = 'on';
        end
    end

    function onPollSimscape(~, ~)
        if ~isvalid(fig) || stopFlag || isempty(activeMdl) || ~bdIsLoaded(activeMdl)
            cleanupLiveTimer(false);
            return;
        end
        simStatus = get_param(activeMdl, 'SimulationStatus');
        if strcmpi(simStatus, 'stopped')
            cleanupLiveTimer(false);
            if isvalid(fig)
                btnRun.Enable = 'on';
            end
            return;
        end

        try
            rtoPlant = get_param([activeMdl '/1_Plant_Sensors'], 'RuntimeObject');
            rtoEst   = get_param([activeMdl '/2_Estimation'], 'RuntimeObject');
            rtoPlan  = get_param([activeMdl '/4_Planning_FSM'], 'RuntimeObject');
            rtoEval  = get_param([activeMdl '/7_Evaluator'], 'RuntimeObject');
            if isempty(rtoPlant) || isempty(rtoEst) || isempty(rtoPlan)
                return;
            end
            gtVec   = double(rtoPlant.OutputPort(2).Data(:));
            estVec  = double(rtoEst.OutputPort(1).Data(:));
            trajVec = double(rtoPlan.OutputPort(1).Data(:));
            fsmVal  = round(double(rtoPlan.OutputPort(2).Data(1)));
            evVec   = zeros(6, 1);
            if ~isempty(rtoEval)
                evVec = double(rtoEval.OutputPort(1).Data(:));
            end
        catch
            return;
        end

        c = liveState.cfg;
        w = liveState.w;
        liveState.gtHist(end+1, :)  = gtVec(1:2)';
        liveState.estHist(end+1, :) = estVec(1:2)';

        set(liveState.hGt,  'XData', liveState.gtHist(:, 1),  'YData', liveState.gtHist(:, 2));
        set(liveState.hEst, 'XData', liveState.estHist(:, 1), 'YData', liveState.estHist(:, 2));

        nPts = round(trajVec(1));
        if nPts > 0 && numel(trajVec) >= 307
            pts = reshape(trajVec(2:307), 51, 6);
            set(liveState.hPlan, 'XData', pts(1:nPts, 1), 'YData', pts(1:nPts, 2));
        end

        % Robot footprint & FOV cone
        ct = cos(gtVec(3)); st = sin(gtVec(3));
        xmin = c.robot.chassis_center_x - 0.5 * c.robot.chassis_length;
        xmax = c.robot.chassis_center_x + 0.5 * c.robot.chassis_length;
        yh = 0.5 * c.robot.robot_width;
        lx = [xmin xmax xmax xmin]; ly = [-yh -yh yh yh];
        set(liveState.hRobot, 'XData', gtVec(1) + ct*lx - st*ly, 'YData', gtVec(2) + st*lx + ct*ly);

        hf = deg2rad(c.sensors.camera_fov_deg * 0.5);
        rg = min(c.sensors.camera_range_max, 3.0);
        cxW = gtVec(1) + ct * c.robot.camera_x;
        cyW = gtVec(2) + st * c.robot.camera_x;
        set(liveState.hFov, 'XData', [cxW, cxW + rg*cos(gtVec(3)-hf), cxW + rg*cos(gtVec(3)+hf)], ...
                            'YData', [cyW, cyW + rg*sin(gtVec(3)-hf), cyW + rg*sin(gtVec(3)+hf)]);

        % Live RGB-D camera render & pixel-based detection
        [rgb, depth, det] = optimus.perception.cameraRenderAndDetect(gtVec(1:3), c.robot, w);
        rgbVis = rgb;
        bCh = rgbVis(:,:,3); bCh(det.lane_mask) = 0.95; rgbVis(:,:,3) = bCh;
        set(liveState.hImgRgb, 'CData', rgbVis);
        set(liveState.hImgDepth, 'CData', depth);
        if det.obstacle_detected && ~isempty(det.obs_bbox)
            set(liveState.hBbox, 'Position', det.obs_bbox, 'Visible', 'on');
            set(liveState.hCent, 'XData', det.obs_centroid_px(1), 'YData', det.obs_centroid_px(2));
            lblObs.Text = sprintf('Camera: OBS %.2f m | tape=%d px', det.obs_range_m, det.lane_pixel_count);
        else
            set(liveState.hBbox, 'Visible', 'off');
            set(liveState.hCent, 'XData', NaN, 'YData', NaN);
            lblObs.Text = sprintf('Camera: CLEAR | tape=%d px', det.lane_pixel_count);
        end

        simTime = 0.0;
        try
            simTime = get_param(activeMdl, 'SimulationTime');
        catch
        end
        stIdx = min(max(fsmVal + 1, 1), numel(stateNames));
        lblFsm.Text   = sprintf('State: %s (t=%.1f s)', stateNames{stIdx}, simTime);
        lblPose.Text  = sprintf('Pose: x=%.2f, y=%.2f m', gtVec(1), gtVec(2));
        lblVel.Text   = sprintf('Cmd: v=%.2f m/s, w=%.2f rad/s', gtVec(4), gtVec(5));
        lblScore.Text = sprintf('Touches: %d | Collisions: %d', round(evVec(1)), round(evVec(2)));
        drawnow limitrate;
    end
end

function p = packLiveParams(cfg)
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
