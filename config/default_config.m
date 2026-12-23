function cfg = default_config()
%DEFAULT_CONFIG Central configuration for the Optimus MATLAB/Simulink stack.
%   Change cfg.urdf_path to swap the robot URDF without editing any block.

    rootDir = fileparts(fileparts(mfilename('fullpath')));

    %% 1. Robot URDF (ONLY line you need to change to swap robots!)
    cfg.urdf_path = fullfile(rootDir, 'config', 'robot_profiles', 'full_car_urdf', 'urdf', 'full_car_urdf.urdf');

    %% 2. Scenario & Mode Selection
    cfg.task = 2;                          % 1 = single lane, 2 = two-lane + obstacles
    cfg.dev_mode = 'disabled';             % 'disabled' | 'control_only' | 'planning_only' | 'estimation_only'
    cfg.odom_source = 'ekf';               % 'ekf' | 'ground_truth'
    cfg.estimator_type = 'ekf_rl';         % 'ekf_rl' | 'wheel_only'
    cfg.planner_algo = 'quintic_spline';   % 'quintic_spline' | 'cubic_spline' | 'step_offset'
    cfg.controller_type = 'pure_pursuit';  % 'pure_pursuit' | 'pid'

    %% 3. Simulation Timing
    cfg.dt = 0.02;                         % Base sample time [s] (50 Hz control/EKF loop)
    cfg.t_end = 20.0;                      % Maximum simulation duration [s]
    cfg.auto_start = true;                 % Auto-trigger /mission/start once READY
    cfg.start_time_s = 0.10;               % Sim time to send /mission/start [s]
    cfg.estop_active = false;              % /safety/estop_active lock
    cfg.use_teleop = false;                % /cmd_vel_teleop override
    cfg.teleop_v = 0.0;
    cfg.teleop_omega = 0.0;

    %% 4. Speed Profile Preset ('safe' | 'fast' | 'turbo')
    cfg.speed_profile = 'fast';
    cfg = apply_profile(cfg, cfg.speed_profile);

    %% 5. Control Parameters (optimus_control/config/control_params.yaml)
    cfg.control.safety_margin = 0.020;     % Subtracted locally from corridor bounds [m]
    cfg.control.v_deadband = 0.0;
    cfg.control.v_stop_eps = 0.02;
    cfg.control.pid_ky = 7.5;
    cfg.control.pid_kpsi = 5.1;
    cfg.control.pid_ki = 0.0;
    cfg.control.pid_integral_limit = 0.5;
    cfg.control.pid_use_feedforward = true;
    cfg.control.pp_lookahead_min = 0.30;
    cfg.control.pp_lookahead_max = 0.90;
    cfg.control.pp_lookahead_gain = 0.25;

    %% 6. Planning & Mission FSM (optimus_planning/config/planning_params.yaml)
    cfg.planning.track_length_m = 10.0;
    cfg.planning.finish_arm_x = 9.20;
    cfg.planning.finish_overshoot_x = 0.35;
    cfg.planning.use_tape_end_finish = true;
    cfg.planning.finish_tape_lost_frames = 5;
    cfg.planning.tape_end_rollout_m = 0.65;
    cfg.planning.switch_time_s = 1.5;
    cfg.planning.switch_length_min_m = 1.2;
    cfg.planning.switch_length_max_m = 1.8;
    cfg.planning.trigger_margin_m = 0.80;
    cfg.planning.clearance_behind_m = 0.35;
    cfg.planning.clearance_ahead_m = 0.50;
    cfg.planning.pass_clearance_margin_m = 0.35;
    cfg.planning.rear_axle_offset_m = 0.0;
    cfg.planning.default_lane_width_m = 0.40;
    cfg.planning.switch_lateral_tol_m = 0.05;
    cfg.planning.switch_heading_tol_rad = 0.10;
    cfg.planning.switch_fallback_extra_m = 0.30;
    cfg.planning.horizon_m = 2.5;
    cfg.planning.ds_m = 0.05;
    cfg.planning.finish_horizon_m = 1.5;
    cfg.planning.default_switch_length_m = 1.5;
    cfg.planning.obstacle_x_margin_m = 0.15;
    cfg.planning.obstacle_y_margin_m = 0.0;
    cfg.planning.max_points = 51;          % Fixed-size trajectory buffer for Simulink buses

    %% 7. Estimation / Sensor Noise (optimus_estimation/config/ekf.yaml)
    cfg.estimation.q_x = 0.05;
    cfg.estimation.q_y = 0.05;
    cfg.estimation.q_theta = 0.02;
    cfg.estimation.q_vx = 0.025;
    cfg.estimation.q_vy = 0.025;
    cfg.estimation.q_omega = 0.01;
    cfg.estimation.fallback_wheel_vx_var = 0.01;
    cfg.estimation.fallback_wheel_vy_var = 0.001;
    cfg.estimation.fallback_imu_omega_var = 0.002;
    cfg.sensors.wheel_vx_noise_std = 0.015;
    cfg.sensors.wheel_slip_bias = 0.0;
    cfg.sensors.imu_omega_noise_std = 0.010;
    cfg.sensors.imu_gyro_bias = 0.0;       % Calibrated gyro (bias removed per ekf.yaml)
    cfg.sensors.camera_range_max = 3.5;
    cfg.sensors.camera_fov_deg = 70.0;
    cfg.sensors.obs_pos_noise_std = 0.015;
    cfg.sensors.seed = 42;

    %% 8. Evaluator (optimus_eval/config/evaluator_params.yaml)
    cfg.eval.footprint_mode = 'wheels';    % 'wheels' | 'chassis'
    cfg.eval.tape_clear_threshold_m = 0.005;
    cfg.eval.tape_clear_ticks = 3;
    cfg.eval.obstacle_clear_threshold_m = 0.010;
    cfg.eval.obstacle_clear_ticks = 3;
    cfg.eval.motion_start_x = 0.020;

    %% 9. Load Robot Geometry from URDF
    cfg.robot = optimus.urdf.loadRobotFromURDF(cfg.urdf_path);

    %% 10. Create World Geometry
    cfg.world = optimus.world.createWorld(cfg.task);
end

function cfg = apply_profile(cfg, profileName)
    switch lower(profileName)
        case 'safe'
            cfg.control.v_max = 0.6;
            cfg.control.omega_max = 2.0;
            cfg.control.a_max = 1.0;
            cfg.control.alpha_max = 4.0;
            cfg.planning.target_speed = 0.6;
        case 'fast'
            cfg.control.v_max = 1.0;
            cfg.control.omega_max = 2.5;
            cfg.control.a_max = 1.5;
            cfg.control.alpha_max = 5.0;
            cfg.planning.target_speed = 1.0;
        case 'turbo'
            cfg.control.v_max = 1.4;
            cfg.control.omega_max = 3.0;
            cfg.control.a_max = 2.0;
            cfg.control.alpha_max = 6.0;
            cfg.planning.target_speed = 1.3;
        otherwise
            error('Unknown speed_profile "%s". Use safe | fast | turbo.', profileName);
    end
end
