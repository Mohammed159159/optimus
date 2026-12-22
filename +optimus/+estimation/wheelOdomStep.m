function x_out = wheelOdomStep(x_in, vx_meas, omega_meas, dt)
%WHEELODOMSTEP Dead-reckoning wheel-only benchmark estimator.
%   Mirrors optimus_estimation/include/optimus_estimation/wheel_odometry_integrator.hpp.

    px = x_in(1);
    py = x_in(2);
    th = x_in(3);

    th_mid = th + 0.5 * omega_meas * dt;
    x_out = [
        px + vx_meas * cos(th_mid) * dt;
        py + vx_meas * sin(th_mid) * dt;
        optimus.control.wrapToPi(th + omega_meas * dt);
        vx_meas;
        0.0;
        omega_meas
    ];
end
