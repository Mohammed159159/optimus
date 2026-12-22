function [x_out, P_out] = ekfStep(x_in, P_in, vx_meas, omega_meas, dt, estCfg, R_vx, R_vy, R_omega)
%EKFSTEP 2D Extended Kalman Filter matching robot_localization ekf.yaml.
%   State: x = [px; py; theta; vx; vy; omega]
%   Fuses:
%     - Conditioned wheel odometry: vx, nonholonomic vy = 0
%     - Conditioned IMU gyro yaw rate: omega
%   Never fuses raw pose (x, y, theta) or linear acceleration (ax, ay).

    px = x_in(1);
    py = x_in(2);
    th = x_in(3);
    vx = x_in(4);
    vy = x_in(5);
    om = x_in(6);

    ct = cos(th);
    st = sin(th);

    % --- Predict ---
    x_pred = [
        px + (vx * ct - vy * st) * dt;
        py + (vx * st + vy * ct) * dt;
        optimus.control.wrapToPi(th + om * dt);
        vx;
        vy;
        om
    ];

    F = eye(6);
    F(1, 3) = (-vx * st - vy * ct) * dt;
    F(1, 4) = ct * dt;
    F(1, 5) = -st * dt;
    F(2, 3) = (vx * ct - vy * st) * dt;
    F(2, 4) = st * dt;
    F(2, 5) = ct * dt;
    F(3, 6) = dt;

    Q = diag([estCfg.q_x, estCfg.q_y, estCfg.q_theta, ...
              estCfg.q_vx, estCfg.q_vy, estCfg.q_omega]) * dt;
    P_pred = F * P_in * F' + Q;

    % --- Update (vx, vy = 0, omega) ---
    H = [0 0 0 1 0 0;
         0 0 0 0 1 0;
         0 0 0 0 0 1];
    z = [vx_meas; 0.0; omega_meas];
    R = diag([max(R_vx, 1e-6), max(R_vy, 1e-6), max(R_omega, 1e-6)]);

    y_innov = z - H * x_pred;
    S = H * P_pred * H' + R;
    K = (P_pred * H') / S;

    x_out = x_pred + K * y_innov;
    x_out(3) = optimus.control.wrapToPi(x_out(3));

    % Joseph form for numerical stability
    I_KH = eye(6) - K * H;
    P_out = I_KH * P_pred * I_KH' + K * R * K';
end
