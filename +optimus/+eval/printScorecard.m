function passed = printScorecard(evalState, cfg, finalState, estErrorRms)
%PRINTSCORECARD Print objective competition scorecard and PASS/FAIL verdict.

    passed = (evalState.finished && ...
              evalState.outer_tape_touches == 0 && ...
              evalState.obstacle_collisions == 0);

    if passed
        verdict = 'PASS';
    else
        verdict = 'FAIL';
    end

    fprintf('\n============================================================\n');
    fprintf('  OPTIMUS MATLAB/SIMULINK SCORECARD  [VERDICT: %s]\n', verdict);
    fprintf('============================================================\n');
    fprintf('  Robot URDF          : %s (%s)\n', cfg.robot.name, cfg.robot.urdf_path);
    fprintf('  Outer width [m]     : %.3f (wheel sep %.3f, radius %.3f)\n', ...
        cfg.robot.robot_width, cfg.robot.wheel_separation, cfg.robot.wheel_radius);
    fprintf('  Task / Profile      : Task %d | %s\n', cfg.task, cfg.speed_profile);
    fprintf('  Stack               : %s | %s | %s\n', ...
        cfg.estimator_type, cfg.planner_algo, cfg.controller_type);
    fprintf('  Finished (>= %.1f m) : %s\n', cfg.world.finish_x, string(evalState.finished));
    fprintf('  Final FSM state     : %d\n', finalState);
    fprintf('  Elapsed time [s]    : %.2f\n', evalState.elapsed_time);
    fprintf('  Outer tape touches  : %d\n', evalState.outer_tape_touches);
    fprintf('  Obstacle collisions : %d\n', evalState.obstacle_collisions);
    fprintf('  Min tape clear [m]  : %.3f\n', evalState.min_tape_clearance);
    if isfinite(evalState.min_obstacle_clearance)
        fprintf('  Min obs clear [m]   : %.3f\n', evalState.min_obstacle_clearance);
    end
    fprintf('  EKF pos RMSE [m]    : %.4f\n', estErrorRms);
    fprintf('============================================================\n\n');
end
