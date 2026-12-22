function [v_cmd, omega_cmd] = purePursuitStep(pose, pts, nPts, targetSpeed, ctrlCfg)
%PUREPURSUITSTEP Geometric Pure Pursuit tracker (port of pure_pursuit_tracker.hpp).

    if nPts <= 0
        v_cmd = 0.0; omega_cmd = 0.0;
        return;
    end

    [~, ~, nearestIdx] = optimus.control.computeTrackingError(pose, pts, nPts);
    refV = pts(nearestIdx, 4);

    if targetSpeed > 0.0
        if refV > 0.0
            vRef = refV;
        else
            vRef = targetSpeed;
        end
    else
        vRef = 0.0;
    end
    vRef = min(max(vRef, 0.0), max(0.0, ctrlCfg.v_max));
    if vRef <= 0.0
        v_cmd = 0.0; omega_cmd = 0.0;
        return;
    end

    ldMin = max(0.05, ctrlCfg.pp_lookahead_min);
    ldMax = max(ldMin, ctrlCfg.pp_lookahead_max);
    ld = min(max(max(0.0, ctrlCfg.pp_lookahead_gain) * vRef + ldMin, ldMin), ldMax);

    goalIdx = nearestIdx;
    while goalIdx < nPts
        dist = hypot(pts(goalIdx, 1) - pose(1), pts(goalIdx, 2) - pose(2));
        if dist >= ld
            break;
        end
        goalIdx = goalIdx + 1;
    end

    dx = pts(goalIdx, 1) - pose(1);
    dy = pts(goalIdx, 2) - pose(2);
    ct = cos(pose(3));
    st = sin(pose(3));
    xLocal = ct * dx + st * dy;
    yLocal = -st * dx + ct * dy;
    ldSq = xLocal * xLocal + yLocal * yLocal;

    if ldSq < 1e-6
        v_cmd = vRef; omega_cmd = 0.0;
        return;
    end

    kappa = (2.0 * yLocal) / ldSq;
    omegaMax = max(0.0, ctrlCfg.omega_max);
    v_cmd = vRef;
    omega_cmd = min(max(vRef * kappa, -omegaMax), omegaMax);
end
