function [v_out, omega_out, lastCmd] = velocitySmootherStep(v_des, omega_des, dt, lastCmd, ctrlCfg)
%VELOCITYSMOOTHERSTEP Euler acceleration ramp with pre-deadband state.
%   Mirrors optimus_control/include/optimus_control/velocity_smoother.hpp.

    if dt <= 0.0
        v_out = 0.0; omega_out = 0.0;
        return;
    end

    vMax = max(0.0, ctrlCfg.v_max);
    omMax = max(0.0, ctrlCfg.omega_max);
    vTarget = min(max(v_des, -vMax), vMax);
    omTarget = min(max(omega_des, -omMax), omMax);

    dvMax = max(0.0, ctrlCfg.a_max) * dt;
    domMax = max(0.0, ctrlCfg.alpha_max) * dt;

    rampedV = min(max(vTarget, lastCmd(1) - dvMax), lastCmd(1) + dvMax);
    rampedOm = min(max(omTarget, lastCmd(2) - domMax), lastCmd(2) + domMax);

    lastCmd = [rampedV, rampedOm];

    v_out = rampedV;
    omega_out = rampedOm;
    if ctrlCfg.v_deadband > 0.0 && abs(v_out) < ctrlCfg.v_deadband
        v_out = 0.0;
    end
end
