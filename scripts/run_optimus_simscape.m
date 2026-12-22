function results = run_optimus_simscape(varargin)
%RUN_OPTIMUS_SIMSCAPE Build/run 3D Simscape Multibody simulation + Optimus stack.
%   Opens Mechanics Explorer showing the imported URDF robot driving through
%   the Task 1 / Task 2 3D environment in closed loop with the Optimus stack.
%
%   Usage:
%       run_optimus_simscape()
%       run_optimus_simscape('task', 2, 'controller', 'pure_pursuit', 'planner', 'quintic_spline')
%       run_optimus_simscape('urdf', 'C:/path/to/my_robot.urdf', 'task', 2, 'rebuild', true)

    p = inputParser;
    addParameter(p, 'urdf', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'task', [], @isnumeric);
    addParameter(p, 'profile', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'estimator', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'odom_source', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'planner', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'controller', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 't_end', [], @isnumeric);
    addParameter(p, 'rebuild', false, @islogical);
    addParameter(p, 'open_explorer', true, @islogical);
    addParameter(p, 'plot', true, @islogical);
    addParameter(p, 'show_camera', false, @islogical);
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
    if ~isempty(opt.profile)
        cfg.speed_profile = char(opt.profile);
        switch lower(cfg.speed_profile)
            case 'safe'
                cfg.control.v_max = 0.6; cfg.control.omega_max = 2.0;
                cfg.control.a_max = 1.0; cfg.control.alpha_max = 4.0;
                cfg.planning.target_speed = 0.6;
            case 'fast'
                cfg.control.v_max = 1.0; cfg.control.omega_max = 2.5;
                cfg.control.a_max = 1.5; cfg.control.alpha_max = 5.0;
                cfg.planning.target_speed = 1.0;
            case 'turbo'
                cfg.control.v_max = 1.4; cfg.control.omega_max = 3.0;
                cfg.control.a_max = 2.0; cfg.control.alpha_max = 6.0;
                cfg.planning.target_speed = 1.3;
        end
    end
    if ~isempty(opt.estimator),   cfg.estimator_type = char(opt.estimator); end
    if ~isempty(opt.odom_source), cfg.odom_source = char(opt.odom_source); end
    if ~isempty(opt.planner),     cfg.planner_algo = char(opt.planner); end
    if ~isempty(opt.controller),  cfg.controller_type = char(opt.controller); end
    if ~isempty(opt.t_end),       cfg.t_end = opt.t_end; end

    rootDir = fileparts(fileparts(mfilename('fullpath')));
    modelPath = fullfile(rootDir, 'models', 'optimus_simscape.slx');
    if opt.rebuild || ~isfile(modelPath) || ~isempty(opt.urdf)
        build_optimus_simscape('urdf', cfg.urdf_path, 'task', cfg.task, 'open', false);
    end

    % Push parameters to base workspace
    assignin('base', 'sim_dt', cfg.dt);
    assignin('base', 'sim_t_end', cfg.t_end);
    assignin('base', 'sim_p', packParams(cfg));

    mdl = 'optimus_simscape';
    if ~bdIsLoaded(mdl)
        load_system(modelPath);
    end
    if opt.open_explorer
        try
            set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on');
        catch
        end
    end

    % Run Simscape 3D closed-loop simulation
    simOut = sim(mdl, 'StopTime', num2str(cfg.t_end));

    t = simOut.tout;
    gt = squeeze(simOut.sim_gt_pose);
    est = squeeze(simOut.sim_est_pose);
    fsm = squeeze(simOut.sim_fsm_state);
    cmd = squeeze(simOut.sim_cmd_vel);
    ev  = squeeze(simOut.sim_eval_metrics);

    if size(gt, 2) ~= numel(t) && size(gt, 1) == numel(t), gt = gt; else, gt = gt'; end
    if size(est, 2) ~= numel(t) && size(est, 1) == numel(t), est = est; else, est = est'; end
    if size(cmd, 2) ~= numel(t) && size(cmd, 1) == numel(t), cmd = cmd; else, cmd = cmd'; end
    if size(ev, 2) ~= numel(t) && size(ev, 1) == numel(t), ev = ev; else, ev = ev'; end
    fsm = fsm(:);

    posErr = hypot(gt(:,1) - est(:,1), gt(:,2) - est(:,2));
    estErrorRms = sqrt(mean(posErr.^2));

    finalEv = ev(end, :);
    evalState = struct('outer_tape_touches', round(finalEv(1)), ...
                       'obstacle_collisions', round(finalEv(2)), ...
                       'min_tape_clearance', finalEv(3), ...
                       'min_obstacle_clearance', finalEv(4), ...
                       'finished', finalEv(5) > 0.5, ...
                       'elapsed_time', finalEv(6));

    passed = optimus.eval.printScorecard(evalState, cfg, fsm(end), estErrorRms);

    results = struct('t',t,'gt',gt,'est',est,'fsm',fsm,'cmd',cmd, ...
                     'eval',evalState,'est_rmse_m',estErrorRms,'passed',passed,'cfg',cfg);
    if opt.plot
        visualize_run(results);
    end
    if opt.show_camera
        show_camera_snapshots(results);
    end
end

function p = packParams(cfg)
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
