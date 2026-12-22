function [v_cmd, omega_cmd, intEy] = pidTrackerStep(pose, pts, nPts, targetSpeed, dt, intEy, ctrlCfg)
%PIDTRACKERSTEP Curvature-feedforward + path-frame PID tracker (port of pid_tracker.hpp).

    if nPts <= 0
        v_cmd = 0.0; omega_cmd = 0.0;
        return;
    end

    [ey, epsi, nearestIdx] = optimus.control.computeTrackingError(pose, pts, nPts);
    refV = pts(nearestIdx, 4);
    refKappa = pts(nearestIdx, 6);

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

    if dt > 0.0 && ctrlCfg.pid_ki > 0.0 && ctrlCfg.pid_integral_limit > 0.0
        lim = ctrlCfg.pid_integral_limit;
        intEy = min(max(intEy + ey * dt, -lim), lim);
    end

    if ctrlCfg.pid_use_feedforward
        omegaFF = vRef * refKappa;
    else
        omegaFF = 0.0;
    end
    omegaFB = -ctrlCfg.pid_ky * ey - ctrlCfg.pid_kpsi * epsi - ctrlCfg.pid_ki * intEy;
    omegaMax = max(0.0, ctrlCfg.omega_max);

    v_cmd = vRef;
    omega_cmd = min(max(omegaFF + omegaFB, -omegaMax), omegaMax);
end
