function results = run_optimus_sim(varargin)
%RUN_OPTIMUS_SIM Run the Optimus Simulink simulation with clean URDF swapping.
%
%   Usage:
%       run_optimus_sim()
%       run_optimus_sim('task', 2, 'controller', 'pure_pursuit', 'planner', 'quintic_spline')
%       run_optimus_sim('urdf', 'path/to/my_robot.urdf', 'task', 2, 'profile', 'fast')
%       run_optimus_sim('open_model', true, 'plot', true)
%
%   Name-Value options:
%       'urdf'        : Path to any differential-drive .urdf file
%       'task'        : 1 (single lane) | 2 (two-lane + obstacles)
%       'profile'     : 'safe' | 'fast' | 'turbo'
%       'estimator'   : 'ekf_rl' | 'wheel_only'
%       'odom_source' : 'ekf' | 'ground_truth'
%       'planner'     : 'quintic_spline' | 'cubic_spline' | 'step_offset'
%       'controller'  : 'pure_pursuit' | 'pid'
%       't_end'       : Stop time [s]
%       'rebuild'     : true/false (rebuild optimus_sim.slx)
%       'open_model'  : true/false (open Simulink diagram)
%       'plot'        : true/false (generate summary plot)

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
    addParameter(p, 'open_model', false, @islogical);
    addParameter(p, 'plot', true, @islogical);
    parse(p, varargin{:});
    opt = p.Results;

    % Build config from defaults + overrides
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

    % Ensure model exists
    rootDir = fileparts(fileparts(mfilename('fullpath')));
    modelPath = fullfile(rootDir, 'models', 'optimus_sim.slx');
    if opt.rebuild || ~isfile(modelPath)
        build_optimus_model(opt.open_model);
    end

    % Push parameters to base workspace (used by Simulink Parameter sim_p)
    assignin('base', 'sim_dt', cfg.dt);
    assignin('base', 'sim_t_end', cfg.t_end);
    assignin('base', 'sim_p', packSimParams(cfg));

    mdl = 'optimus_sim';
    if ~bdIsLoaded(mdl)
        load_system(modelPath);
    end
    if opt.open_model
        open_system(mdl);
    end

    % Run Simulink simulation
    simOut = sim(mdl, 'StopTime', num2str(cfg.t_end));

    % Extract logged arrays
    t = simOut.tout;
    gt = squeeze(simOut.sim_gt_pose);
    est = squeeze(simOut.sim_est_pose);
    fsm = squeeze(simOut.sim_fsm_state);
    cmd = squeeze(simOut.sim_cmd_vel);
    ev  = squeeze(simOut.sim_eval_metrics);

    % Normalize shapes to [N x C]
    if size(gt, 2) ~= numel(t) && size(gt, 1) == numel(t), gt = gt; else, gt = gt'; end
    if size(est, 2) ~= numel(t) && size(est, 1) == numel(t), est = est; else, est = est'; end
    if size(cmd, 2) ~= numel(t) && size(cmd, 1) == numel(t), cmd = cmd; else, cmd = cmd'; end
    if size(ev, 2) ~= numel(t) && size(ev, 1) == numel(t), ev = ev; else, ev = ev'; end
    fsm = fsm(:);

    % Compute EKF position RMSE
    posErr = hypot(gt(:,1) - est(:,1), gt(:,2) - est(:,2));
    estErrorRms = sqrt(mean(posErr.^2));

    % Build evalState struct for scorecard
    finalEv = ev(end, :);
    evalState = struct();
    evalState.outer_tape_touches = round(finalEv(1));
    evalState.obstacle_collisions = round(finalEv(2));
    evalState.min_tape_clearance = finalEv(3);
    evalState.min_obstacle_clearance = finalEv(4);
    evalState.finished = (finalEv(5) > 0.5);
    evalState.elapsed_time = finalEv(6);

    passed = optimus.eval.printScorecard(evalState, cfg, fsm(end), estErrorRms);

    results = struct();
    results.t = t;
    results.gt = gt;
    results.est = est;
    results.fsm = fsm;
    results.cmd = cmd;
    results.eval = evalState;
    results.est_rmse_m = estErrorRms;
    results.passed = passed;
    results.cfg = cfg;

    if opt.plot
        visualize_run(results);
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

    p = struct();
    p.dt = cfg.dt;
    p.task = double(cfg.task);
    p.auto_start = double(cfg.auto_start);
    p.start_time_s = cfg.start_time_s;
    p.estop_active = double(cfg.estop_active);
    p.use_teleop = double(cfg.use_teleop);
    p.teleop_v = cfg.teleop_v;
    p.teleop_omega = cfg.teleop_omega;
    p.wheel_radius = cfg.robot.wheel_radius;
    p.wheel_separation = cfg.robot.wheel_separation;
    p.wheel_width = cfg.robot.wheel_width;
    p.chassis_length = cfg.robot.chassis_length;
    p.chassis_width = cfg.robot.chassis_width;
    p.chassis_center_x = cfg.robot.chassis_center_x;
    p.caster_x = cfg.robot.caster_x;
    p.caster_radius = cfg.robot.caster_radius;
    p.robot_width = cfg.robot.robot_width;
    p.num_lanes = double(cfg.world.num_lanes);
    p.lane_width = cfg.world.lane_width;
    p.tape_width = cfg.world.tape_width;
    p.tape_x_max = cfg.world.tape_x_max;
    p.finish_x = cfg.world.finish_x;
    p.outer_tapes_y = outerTapes;
    p.center_tape_y = centerTape;
    p.has_center_tape = hasCenterTape;
    p.num_obs = double(numel(cfg.world.obstacles));
    p.obs_mat = obsMat;
    p.est_mode = estMode;
    p.use_gt_odom = useGtOdom;
    p.wheel_vx_noise = cfg.sensors.wheel_vx_noise_std;
    p.imu_om_noise = cfg.sensors.imu_omega_noise_std;
    p.imu_bias = cfg.sensors.imu_gyro_bias;
    p.cam_range = cfg.sensors.camera_range_max;
    p.cam_fov_rad = deg2rad(cfg.sensors.camera_fov_deg);
    p.q_x = cfg.estimation.q_x;
    p.q_y = cfg.estimation.q_y;
    p.q_th = cfg.estimation.q_theta;
    p.q_vx = cfg.estimation.q_vx;
    p.q_vy = cfg.estimation.q_vy;
    p.q_om = cfg.estimation.q_omega;
    p.r_vx = cfg.estimation.fallback_wheel_vx_var;
    p.r_vy = cfg.estimation.fallback_wheel_vy_var;
    p.r_om = cfg.estimation.fallback_imu_omega_var;
    p.plan_algo = planAlgo;
    p.target_speed = cfg.planning.target_speed;
    p.track_length_m = cfg.planning.track_length_m;
    p.finish_arm_x = cfg.planning.finish_arm_x;
    p.finish_overshoot_x = cfg.planning.finish_overshoot_x;
    p.finish_tape_lost_frames = double(cfg.planning.finish_tape_lost_frames);
    p.tape_end_rollout_m = cfg.planning.tape_end_rollout_m;
    p.switch_time_s = cfg.planning.switch_time_s;
    p.switch_len_min = cfg.planning.switch_length_min_m;
    p.switch_len_max = cfg.planning.switch_length_max_m;
    p.trigger_margin_m = cfg.planning.trigger_margin_m;
    p.clear_behind_m = cfg.planning.clearance_behind_m;
    p.clear_ahead_m = cfg.planning.clearance_ahead_m;
    p.pass_clear_m = cfg.planning.pass_clearance_margin_m;
    p.sw_lat_tol = cfg.planning.switch_lateral_tol_m;
    p.sw_hdg_tol = cfg.planning.switch_heading_tol_rad;
    p.sw_fb_extra = cfg.planning.switch_fallback_extra_m;
    p.horizon_m = cfg.planning.horizon_m;
    p.ds_m = cfg.planning.ds_m;
    p.finish_horizon_m = cfg.planning.finish_horizon_m;
    p.default_sw_len = cfg.planning.default_switch_length_m;
    p.ctrl_mode = ctrlMode;
    p.v_max = cfg.control.v_max;
    p.omega_max = cfg.control.omega_max;
    p.a_max = cfg.control.a_max;
    p.alpha_max = cfg.control.alpha_max;
    p.v_deadband = cfg.control.v_deadband;
    p.pid_ky = cfg.control.pid_ky;
    p.pid_kpsi = cfg.control.pid_kpsi;
    p.pid_ki = cfg.control.pid_ki;
    p.pid_int_lim = cfg.control.pid_integral_limit;
    p.pid_ff = double(cfg.control.pid_use_feedforward);
    p.pp_ld_min = cfg.control.pp_lookahead_min;
    p.pp_ld_max = cfg.control.pp_lookahead_max;
    p.pp_ld_gain = cfg.control.pp_lookahead_gain;
    p.foot_chassis = footChassis;
    p.tape_clear_thr = cfg.eval.tape_clear_threshold_m;
    p.tape_clear_ticks = double(cfg.eval.tape_clear_ticks);
    p.obs_clear_thr = cfg.eval.obstacle_clear_threshold_m;
    p.obs_clear_ticks = double(cfg.eval.obstacle_clear_ticks);
    p.motion_start_x = cfg.eval.motion_start_x;
end
