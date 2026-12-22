function allPassed = run_tests()
%RUN_TESTS Fast L1 unit tests for the pure-MATLAB Optimus core (no Simulink needed).
%   Mirrors `colcon test` in the ROS 2 repo.

    fprintf('\n[Optimus L1 Tests] Running unit tests...\n');
    cfg = default_config();
    nPass = 0; nFail = 0;

    % Test 1: URDF parser extracts exact baseline geometry
    try
        r = optimus.urdf.loadRobotFromURDF(cfg.urdf_path);
        assert(abs(r.wheel_radius - 0.035) < 1e-6);
        assert(abs(r.wheel_separation - 0.215) < 1e-6);
        assert(abs(r.robot_width - 0.240) < 1e-6);
        assert(r.total_mass > 2.5);
        fprintf('  [PASS] URDF parser geometry & mass\n'); nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] URDF parser: %s\n', ME.message); nFail = nFail + 1;
    end

    % Test 2: Covariance conditioner replaces zero with fallback
    try
        [vxv, vyv, omv] = optimus.estimation.covarianceConditioner(0, -1, 0.005, cfg.estimation);
        assert(vxv == cfg.estimation.fallback_wheel_vx_var);
        assert(vyv == cfg.estimation.fallback_wheel_vy_var);
        assert(omv == 0.005);
        fprintf('  [PASS] Covariance conditioner\n'); nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] Covariance conditioner: %s\n', ME.message); nFail = nFail + 1;
    end

    % Test 3: EKF forward propagation
    try
        x = zeros(6, 1); P = eye(6) * 0.01;
        for k = 1:50
            [x, P] = optimus.estimation.ekfStep(x, P, 1.0, 0.0, 0.02, cfg.estimation, 0.01, 0.001, 0.002);
        end
        assert(x(1) > 0.7 && abs(x(2)) < 1e-3);
        fprintf('  [PASS] EKF 2D propagation\n'); nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] EKF propagation: %s\n', ME.message); nFail = nFail + 1;
    end

    % Test 4: Quintic trajectory generator endpoints
    try
        env = struct('progress_s', 0.0, 'track_y_offset', 0.0, 'track_heading', 0.0, ...
            'lane_width', 0.40, 'num_lanes', 2, 'obstacles', zeros(4,7), 'num_obstacles', 0);
        [pts, nPts] = optimus.planning.generateTrajectory(2, 1.0, env, 1, 0.0, 1.5, 'quintic_spline', cfg.planning);
        assert(nPts > 10);
        assert(abs(pts(1, 2) - 0.0) < 1e-6);
        assert(abs(pts(end, 2) - 0.40) < 1e-3);
        fprintf('  [PASS] Quintic spline trajectory generator\n'); nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] Trajectory generator: %s\n', ME.message); nFail = nFail + 1;
    end

    % Test 5: Velocity smoother ramp & pre-deadband state
    try
        lastCmd = [0.0, 0.0];
        [v1, ~, lastCmd] = optimus.control.velocitySmootherStep(1.0, 0.0, 0.02, lastCmd, cfg.control);
        assert(abs(v1 - cfg.control.a_max * 0.02) < 1e-6);
        assert(all(lastCmd == [v1, 0.0]));
        fprintf('  [PASS] Velocity smoother ramp\n'); nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] Velocity smoother: %s\n', ME.message); nFail = nFail + 1;
    end

    % Test 6: twist_mux priority (estop > teleop > nav)
    try
        [v0, o0, s0] = optimus.safety.twistMuxStep(true, true, 0.5, 0.2, 1.0, 0.1);
        assert(v0 == 0 && o0 == 0 && s0 == 0);
        [v1, o1, s1] = optimus.safety.twistMuxStep(false, true, 0.5, 0.2, 1.0, 0.1);
        assert(v1 == 0.5 && o1 == 0.2 && s1 == 1);
        [v2, o2, s2] = optimus.safety.twistMuxStep(false, false, 0.5, 0.2, 1.0, 0.1);
        assert(v2 == 1.0 && o2 == 0.1 && s2 == 2);
        fprintf('  [PASS] twist_mux priority arbitration\n'); nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] twist_mux: %s\n', ME.message); nFail = nFail + 1;
    end

    % Test 7: Synthetic RGB-D camera renders & detects Task 2 Obstacle 1 & lane tapes
    try
        [~, ~, det] = optimus.perception.cameraRenderAndDetect([2.0, 0.0, 0.0], cfg.robot, cfg.world);
        assert(det.tape_visible, 'Expected lane tape visible at x=2.0');
        assert(det.obstacle_detected, 'Expected Obstacle 1 detected at x=2.0');
        assert(det.obs_range_m > 1.0 && det.obs_range_m < 2.5, 'Unexpected obstacle range');
        fprintf('  [PASS] Synthetic RGB-D camera & pixel detector (obs @ %.2f m)\n', det.obs_range_m);
        nPass = nPass + 1;
    catch ME
        fprintf('  [FAIL] Synthetic RGB-D camera: %s\n', ME.message); nFail = nFail + 1;
    end

    allPassed = (nFail == 0);
    fprintf('[Optimus L1 Tests] Result: %d passed, %d failed\n\n', nPass, nFail);
end
