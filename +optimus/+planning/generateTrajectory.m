function [pts, nPts] = generateTrajectory(mode, targetSpeed, env, currentLane, switchStartS, switchLenM, algo, planCfg)
%GENERATETRAJECTORY Local trajectory generator matching trajectory_generator_base.py.
%   algo: 'quintic_spline' | 'cubic_spline' | 'step_offset'
%   pts: [maxPts x 9] matrix with columns:
%        [x, y, theta, v, omega, curvature, left_bound, right_bound, t_from_start]

    maxPts = planCfg.max_points;
    pts = zeros(maxPts, 9);
    if mode == 0 % STOP
        nPts = 0;
        return;
    end

    laneW = env.lane_width;
    if laneW <= 0
        laneW = planCfg.default_lane_width_m;
    end
    ds = max(planCfg.ds_m, 1e-3);
    isFinish = (mode == 4);
    if isFinish
        horizon = planCfg.finish_horizon_m;
        speed = 0.0;
    else
        horizon = planCfg.horizon_m;
        speed = max(targetSpeed, 0.0);
    end

    nSteps = min(max(1, round(horizon / ds)), maxPts - 1);
    nPts = nSteps + 1;

    isSwitch = (mode == 2 || mode == 3);
    if isSwitch
        if mode == 2 % SWITCH_LEFT
            y0 = 0.0; y1 = laneW;
        else         % SWITCH_RIGHT
            y0 = laneW; y1 = 0.0;
        end
        dy = y1 - y0;
        if isnan(switchStartS)
            s0 = env.progress_s;
        else
            s0 = switchStartS;
        end
        if isnan(switchLenM)
            L = max(planCfg.default_switch_length_m, 0.2);
        else
            L = max(switchLenM, 0.2);
        end
    else
        if currentLane == 2
            dConst = laneW;
        else
            dConst = 0.0;
        end
    end

    cosH = cos(env.track_heading);
    sinH = sin(env.track_heading);
    tAccum = 0.0;
    prevX = 0.0;
    prevY = 0.0;

    for i = 1:nPts
        s = env.progress_s + (i - 1) * ds;
        if isSwitch
            u = (s - s0) / L;
            if u < 0.0
                d = y0; dd = 0.0; ddd = 0.0;
            elseif u >= 1.0
                d = y1; dd = 0.0; ddd = 0.0;
            else
                [p, dp, ddp] = evalProfile(u, algo);
                d = y0 + dy * p;
                dd = (dy / L) * dp;
                ddd = (dy / (L * L)) * ddp;
            end
            curvature = ddd / ((1.0 + dd * dd)^1.5);
            omega = speed * curvature;
        else
            d = dConst;
            dd = 0.0;
            curvature = 0.0;
            omega = 0.0;
        end

        x = cosH * s - sinH * d;
        y = env.track_y_offset + sinH * s + cosH * d;
        theta = optimus.control.wrapToPi(env.track_heading + atan2(dd, 1.0));

        if i > 1 && speed > 1e-6
            tAccum = tAccum + hypot(x - prevX, y - prevY) / speed;
        end
        prevX = x;
        prevY = y;

        [leftB, rightB] = corridorBounds(mode, s, d, laneW, currentLane, env, planCfg);
        pts(i, :) = [x, y, theta, speed, omega, curvature, leftB, rightB, tAccum];
    end
end

function [p, dp, ddp] = evalProfile(u, algo)
    switch lower(algo)
        case 'quintic_spline'
            om = 1.0 - u;
            p = u^3 * (10.0 - 15.0 * u + 6.0 * u^2);
            dp = 30.0 * u^2 * om^2;
            ddp = 60.0 * u * (1.0 - 3.0 * u + 2.0 * u^2);
        case 'cubic_spline'
            p = 3.0 * u^2 - 2.0 * u^3;
            dp = 6.0 * u * (1.0 - u);
            ddp = 6.0 * (1.0 - 2.0 * u);
        case 'step_offset'
            p = 1.0; dp = 0.0; ddp = 0.0;
        otherwise
            error('optimus:planning:UnknownAlgo', 'Unknown planner_algo "%s".', algo);
    end
end

function [leftB, rightB] = corridorBounds(mode, s, d, laneW, currentLane, env, cfg)
    if (mode == 2 || mode == 3) && env.num_lanes >= 2
        dMin = -0.5 * laneW;
        dMax = 1.5 * laneW;
    elseif currentLane == 2
        dMin = 0.5 * laneW;
        dMax = 1.5 * laneW;
    else
        dMin = -0.5 * laneW;
        dMax = 0.5 * laneW;
    end

    for j = 1:env.num_obstacles
        obs = env.obstacles(j, :); % [id, x_front, length, d_center, width, lane_id, confirmed]
        if obs(7) <= 0
            continue;
        end
        if s >= obs(2) - cfg.obstacle_x_margin_m && s <= obs(2) + obs(3) + cfg.obstacle_x_margin_m
            halfW = 0.5 * obs(5) + cfg.obstacle_y_margin_m;
            obsRight = obs(4) - halfW;
            obsLeft = obs(4) + halfW;
            if obs(4) < d
                dMin = max(dMin, obsLeft);
            elseif obs(4) > d
                dMax = min(dMax, obsRight);
            else
                dMin = d;
                dMax = d;
            end
        end
    end
    leftB = max(0.0, dMax - d);
    rightB = max(0.0, d - dMin);
end
