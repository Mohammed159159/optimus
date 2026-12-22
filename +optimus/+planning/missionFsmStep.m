function [fsm, trajMode, currentLane] = missionFsmStep(fsm, env, speed, lateralOffset, headingError, cmdStart, cmdStop, cmdReset, taskMode, planCfg)
%MISSIONFSMSTEP Deterministic 9-state Mission FSM (exact port of mission_fsm.py).
%   Supports:
%     - Lifecycle: IDLE -> READY -> FOLLOW_RIGHT <-> SWITCH_LEFT <-> FOLLOW_LEFT <-> SWITCH_RIGHT -> FINISH
%     - Speed-adaptive switch trigger: L_switch(v) = clamp(v * switch_time_s, min, max)
%     - Adjacent-lane clearance check & pass-clearance lock
%     - Gated two-signal finish rule (arming gate + tape-end rollout + odom backstop)

    IDLE = 0; READY = 1; STOPPED = 2; ERROR = 3;
    FOLLOW_RIGHT = 4; SWITCH_LEFT = 5; FOLLOW_LEFT = 6; SWITCH_RIGHT = 7; FINISH = 8;

    % Service commands
    if cmdReset
        fsm.state = IDLE;
        fsm.pass_locks = zeros(0, 3);  % [obstacle_id, lane, rear_edge_s]
        fsm.switch_start_s = NaN;
        fsm.switch_length_m = NaN;
        fsm.switch_lock_id = -1;
        fsm.tape_end_s = NaN;
        fsm.tape_end_confirmed = false;
        fsm.resume_state = -1;
    elseif cmdStop
        if fsm.state ~= IDLE && fsm.state ~= ERROR && fsm.state ~= STOPPED
            if fsm.state == READY || isRunning(fsm.state)
                fsm.resume_state = fsm.state;
            else
                fsm.resume_state = -1;
            end
            fsm.state = STOPPED;
        end
    elseif cmdStart
        if fsm.state == READY
            fsm.pass_locks = zeros(0, 3);
            fsm.switch_start_s = NaN;
            fsm.switch_length_m = NaN;
            fsm.switch_lock_id = -1;
            fsm.tape_end_s = NaN;
            fsm.tape_end_confirmed = false;
            fsm.state = FOLLOW_RIGHT;
        elseif fsm.state == STOPPED && fsm.resume_state >= 0
            r = fsm.resume_state;
            fsm.resume_state = -1;
            if r == READY
                fsm.state = FOLLOW_RIGHT;
            elseif r == SWITCH_LEFT
                fsm.pass_locks = removeLock(fsm.pass_locks, fsm.switch_lock_id);
                fsm.switch_lock_id = -1;
                fsm.switch_start_s = NaN;
                fsm.switch_length_m = NaN;
                fsm.state = FOLLOW_RIGHT;
            elseif r == SWITCH_RIGHT
                fsm.pass_locks = removeLock(fsm.pass_locks, fsm.switch_lock_id);
                fsm.switch_lock_id = -1;
                fsm.switch_start_s = NaN;
                fsm.switch_length_m = NaN;
                fsm.state = FOLLOW_LEFT;
            else
                fsm.state = r;
            end
        end
    end

    % Main tick
    if fsm.state == IDLE
        fsm.state = READY;
    elseif isRunning(fsm.state)
        % 1. Finish rule
        if checkFinish(fsm, env, planCfg)
            fsm.state = FINISH;
        elseif taskMode == 2
            % 2. Refresh pass locks
            fsm = refreshPassLocks(fsm, env, planCfg);
            if fsm.state == SWITCH_LEFT || fsm.state == SWITCH_RIGHT
                fsm = checkSwitchComplete(fsm, env, lateralOffset, headingError, planCfg);
            else
                fsm = checkSwitchTrigger(fsm, env, speed, planCfg);
            end
        end
    end

    % Current lane (source lane while switching)
    if fsm.state == FOLLOW_LEFT || fsm.state == SWITCH_RIGHT
        currentLane = 2; % LEFT
    else
        currentLane = 1; % RIGHT
    end

    % Trajectory mode output
    switch fsm.state
        case {FOLLOW_RIGHT, FOLLOW_LEFT}
            trajMode = 1; % LANE_KEEP
        case SWITCH_LEFT
            trajMode = 2; % SWITCH_LEFT
        case SWITCH_RIGHT
            trajMode = 3; % SWITCH_RIGHT
        case FINISH
            trajMode = 4; % FINISH
        otherwise
            trajMode = 0; % STOP
    end
end

function tf = isRunning(st)
    tf = (st == 4 || st == 5 || st == 6 || st == 7);
end

function locks = removeLock(locks, lockId)
    if isempty(locks)
        return;
    end
    locks(locks(:, 1) == lockId, :) = [];
end

function tf = checkFinish(fsm, env, cfg)
    s = env.progress_s;
    if s >= cfg.track_length_m + cfg.finish_overshoot_x
        tf = true;
        return;
    end
    tf = false;
    if ~cfg.use_tape_end_finish
        return;
    end
    if env.tape_lost_frames == 0
        return;
    end
    if isnan(fsm.tape_end_s)
        fsm.tape_end_s = s;
    end
    if s < cfg.finish_arm_x
        return;
    end
    if env.tape_lost_frames >= cfg.finish_tape_lost_frames
        fsm.tape_end_confirmed = true;
    end
    if ~fsm.tape_end_confirmed
        return;
    end
    sEnd = max(fsm.tape_end_s, cfg.finish_arm_x);
    if s >= sEnd + cfg.tape_end_rollout_m
        tf = true;
    end
end

function fsm = refreshPassLocks(fsm, env, cfg)
    if isempty(fsm.pass_locks)
        return;
    end
    rearAxleS = env.progress_s - cfg.rear_axle_offset_m;
    keep = false(size(fsm.pass_locks, 1), 1);
    for i = 1:size(fsm.pass_locks, 1)
        obsId = fsm.pass_locks(i, 1);
        rearEdge = fsm.pass_locks(i, 3);
        % Update rearEdge if obstacle still visible
        for j = 1:env.num_obstacles
            if env.obstacles(j, 1) == obsId
                rearEdge = max(rearEdge, env.obstacles(j, 2) + env.obstacles(j, 3));
                fsm.pass_locks(i, 3) = rearEdge;
            end
        end
        cleared = rearEdge <= (rearAxleS - cfg.pass_clearance_margin_m);
        if ~cleared || obsId == fsm.switch_lock_id
            keep(i) = true;
        end
    end
    fsm.pass_locks = fsm.pass_locks(keep, :);
end

function fsm = checkSwitchTrigger(fsm, env, speed, cfg)
    if fsm.state == 6 % FOLLOW_LEFT
        lane = 2; target = 1;
    else
        lane = 1; target = 2;
    end

    lSwitch = min(max(max(speed, 0.0) * cfg.switch_time_s, cfg.switch_length_min_m), cfg.switch_length_max_m);
    dTrigger = lSwitch + cfg.trigger_margin_m;
    s = env.progress_s;

    bestIdx = 0;
    bestXFront = inf;
    for j = 1:env.num_obstacles
        obs = env.obstacles(j, :); % [id, x_front, length, d_center, width, lane_id, confirmed]
        if obs(7) > 0 && (obs(6) == lane || obs(6) == 3)
            d = obs(2) - s;
            if d > 0.0 && d <= dTrigger && obs(2) < bestXFront
                bestXFront = obs(2);
                bestIdx = j;
            end
        end
    end
    if bestIdx == 0
        return;
    end

    blocker = env.obstacles(bestIdx, :);
    % Check if target lane is pass-locked
    for i = 1:size(fsm.pass_locks, 1)
        if fsm.pass_locks(i, 2) == target && fsm.pass_locks(i, 1) ~= fsm.switch_lock_id
            return;
        end
    end
    % Check adjacent lane clearance window
    lo = s - cfg.clearance_behind_m;
    hi = s + lSwitch + cfg.clearance_ahead_m;
    for j = 1:env.num_obstacles
        obs = env.obstacles(j, :);
        obsRear = obs(2) + obs(3);
        if obs(7) > 0 && (obs(6) == target || obs(6) == 3) && obs(2) <= hi && obsRear >= lo
            return;
        end
    end

    % Commit lane switch
    fsm.pass_locks(end+1, :) = [blocker(1), lane, blocker(2) + blocker(3)];
    fsm.switch_lock_id = blocker(1);
    fsm.switch_start_s = s;
    fsm.switch_length_m = lSwitch;
    if target == 2
        fsm.state = 5; % SWITCH_LEFT
    else
        fsm.state = 7; % SWITCH_RIGHT
    end
end

function fsm = checkSwitchComplete(fsm, env, lateralOffset, headingError, cfg)
    laneW = env.lane_width;
    if laneW <= 0
        laneW = cfg.default_lane_width_m;
    end
    if fsm.state == 5 % SWITCH_LEFT
        targetY = laneW;
        followState = 6; % FOLLOW_LEFT
    else
        targetY = 0.0;
        followState = 4; % FOLLOW_RIGHT
    end

    aligned = (abs(lateralOffset - targetY) <= cfg.switch_lateral_tol_m) && ...
              (abs(headingError) <= cfg.switch_heading_tol_rad);
    travelled = env.progress_s - fsm.switch_start_s;
    fallback = travelled >= (fsm.switch_length_m + cfg.switch_fallback_extra_m);

    if aligned || fallback
        fsm.switch_lock_id = -1;
        fsm.switch_start_s = NaN;
        fsm.switch_length_m = NaN;
        fsm.state = followState;
    end
end
