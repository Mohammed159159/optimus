function [vx_var, vy_var, omega_var] = covarianceConditioner(raw_vx_var, raw_vy_var, raw_omega_var, estCfg)
%COVARIANCECONDITIONER Replace zero/invalid sensor covariances with fallbacks.
%   Mirrors optimus_estimation/src/sensor_covariance_node.cpp so the EKF never
%   diverges on zero-covariance simulator outputs while passing positive values through.

    if raw_vx_var > 0
        vx_var = raw_vx_var;
    else
        vx_var = estCfg.fallback_wheel_vx_var;
    end

    if raw_vy_var > 0
        vy_var = raw_vy_var;
    else
        vy_var = estCfg.fallback_wheel_vy_var;
    end

    if raw_omega_var > 0
        omega_var = raw_omega_var;
    else
        omega_var = estCfg.fallback_imu_omega_var;
    end
end
