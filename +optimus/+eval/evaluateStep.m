function [evalState, tapeClearance, obsClearance] = evaluateStep(evalState, gtPose, robot, world, evalCfg, t)
%EVALUATESTEP Ground-truth footprint clearance, tape touch, & collision evaluator.
%   Mirrors optimus_eval/optimus_eval/evaluator.py using the URDF robot geometry.

    x = gtPose(1);
    y = gtPose(2);
    th = gtPose(3);

    if ~evalState.motion_started && x >= evalCfg.motion_start_x
        evalState.motion_started = true;
        evalState.start_time = t;
    end

    % Compute robot footprint AABB corners in world frame
    if strcmpi(evalCfg.footprint_mode, 'chassis')
        xMinLocal = robot.chassis_center_x - 0.5 * robot.chassis_length;
        xMaxLocal = robot.chassis_center_x + 0.5 * robot.chassis_length;
        yHalf = 0.5 * robot.chassis_width;
        cornersLocal = [xMinLocal, -yHalf; xMaxLocal, -yHalf; xMaxLocal, yHalf; xMinLocal, yHalf];
    else
        % 'wheels' mode: drive wheel outer envelope + caster
        xMinLocal = -robot.wheel_radius;
        xMaxLocal = max(robot.wheel_radius, robot.caster_x + robot.caster_radius);
        yHalf = 0.5 * (robot.wheel_separation + robot.wheel_width);
        cornersLocal = [xMinLocal, -yHalf; xMaxLocal, -yHalf; xMaxLocal, yHalf; xMinLocal, yHalf];
    end

    ct = cos(th); st = sin(th);
    wx = x + ct * cornersLocal(:, 1) - st * cornersLocal(:, 2);
    wy = y + st * cornersLocal(:, 1) + ct * cornersLocal(:, 2);
    robYMin = min(wy); robYMax = max(wy);
    robXMin = min(wx); robXMax = max(wx);

    % 1. Tape clearance
    tapeHalf = 0.5 * world.tape_width;
    outerClear = inf;
    for k = 1:numel(world.outer_tapes_y)
        ty = world.outer_tapes_y(k);
        if ty < y
            c = robYMin - (ty + tapeHalf);
        else
            c = (ty - tapeHalf) - robYMax;
        end
        outerClear = min(outerClear, c);
    end

    centerClear = inf;
    for k = 1:numel(world.center_tapes_y)
        ty = world.center_tapes_y(k);
        if abs(y - ty) <= (yHalf + tapeHalf)
            centerClear = -min(robYMax - (ty - tapeHalf), (ty + tapeHalf) - robYMin);
        else
            centerClear = min(centerClear, abs(y - ty) - yHalf - tapeHalf);
        end
    end

    tapeClearance = min(outerClear, centerClear);
    if evalState.motion_started && x <= world.finish_x
        evalState.min_tape_clearance = min(evalState.min_tape_clearance, tapeClearance);
    end

    % Hysteresis counters for outer tape touch
    if outerClear <= 0
        if ~evalState.in_outer_touch
            evalState.outer_tape_touches = evalState.outer_tape_touches + 1;
            evalState.in_outer_touch = true;
            evalState.outer_clear_ticks = 0;
        end
    elseif outerClear > evalCfg.tape_clear_threshold_m
        evalState.outer_clear_ticks = evalState.outer_clear_ticks + 1;
        if evalState.outer_clear_ticks >= evalCfg.tape_clear_ticks
            evalState.in_outer_touch = false;
        end
    end

    % 2. Obstacle clearance (exact 2D AABB separation)
    obsClearance = inf;
    for i = 1:numel(world.obstacles)
        o = world.obstacles(i);
        dx = max([0, (o.x - 0.5 * o.length) - robXMax, robXMin - (o.x + 0.5 * o.length)]);
        dy = max([0, (o.y - 0.5 * o.width) - robYMax, robYMin - (o.y + 0.5 * o.width)]);
        d = hypot(dx, dy);
        obsClearance = min(obsClearance, d);
    end
    if evalState.motion_started && isfinite(obsClearance)
        evalState.min_obstacle_clearance = min(evalState.min_obstacle_clearance, obsClearance);
    end

    if obsClearance <= 0
        if ~evalState.in_obs_collision
            evalState.obstacle_collisions = evalState.obstacle_collisions + 1;
            evalState.in_obs_collision = true;
            evalState.obs_clear_ticks = 0;
        end
    elseif obsClearance > evalCfg.obstacle_clear_threshold_m
        evalState.obs_clear_ticks = evalState.obs_clear_ticks + 1;
        if evalState.obs_clear_ticks >= evalCfg.obstacle_clear_ticks
            evalState.in_obs_collision = false;
        end
    end

    if evalState.motion_started && ~evalState.finished && x >= world.finish_x
        evalState.finished = true;
        evalState.elapsed_time = t - evalState.start_time;
    end
end
