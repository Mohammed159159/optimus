function fig = visualize_run(results)
%VISUALIZE_RUN Plot Optimus 2D trajectory, URDF footprint, velocities, and FSM state.

    cfg = results.cfg;
    w = cfg.world;
    t = results.t;
    gt = results.gt;
    est = results.est;
    cmd = results.cmd;
    fsm = results.fsm;

    fig = figure('Name', sprintf('Optimus Task %d (%s)', cfg.task, cfg.robot.name), ...
                 'Color', 'w', 'Position', [100 80 1100 680]);
    tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('Optimus Task %d | URDF: %s | %s + %s + %s | PASS: %s', ...
        cfg.task, cfg.robot.name, cfg.estimator_type, cfg.planner_algo, ...
        cfg.controller_type, string(results.passed)), 'FontWeight', 'bold');

    % 1. Top-down 2D trajectory
    ax1 = nexttile; hold(ax1, 'on'); grid(ax1, 'on'); axis(ax1, 'equal');
    % Draw tapes
    for k = 1:numel(w.outer_tapes_y)
        ty = w.outer_tapes_y(k);
        plot(ax1, [w.tape_x_min, w.tape_x_max], [ty, ty], 'k-', 'LineWidth', 2.2);
    end
    for k = 1:numel(w.center_tapes_y)
        ty = w.center_tapes_y(k);
        plot(ax1, [w.tape_x_min, w.tape_x_max], [ty, ty], 'k--', 'LineWidth', 1.4);
    end
    xline(ax1, w.finish_x, 'g--', 'LineWidth', 1.8, 'DisplayName', 'Finish');
    % Draw obstacles
    for i = 1:numel(w.obstacles)
        o = w.obstacles(i);
        rectangle(ax1, 'Position', [o.x - 0.5*o.length, o.y - 0.5*o.width, o.length, o.width], ...
            'FaceColor', [0.75 0.52 0.32], 'EdgeColor', 'k', 'LineWidth', 1.2);
    end
    plot(ax1, gt(:,1), gt(:,2), 'b-', 'LineWidth', 2.0, 'DisplayName', 'Ground Truth');
    plot(ax1, est(:,1), est(:,2), 'r--', 'LineWidth', 1.4, 'DisplayName', 'EKF Estimate');
    xlim(ax1, [-0.6, 10.8]);
    ylim(ax1, [-0.5, 0.9]);
    xlabel(ax1, 'x [m]'); ylabel(ax1, 'y [m]');
    title(ax1, 'Top-Down Trajectory (URDF Footprint Envelope)');
    legend(ax1, 'Location', 'northwest');

    % 2. Commanded Velocities
    ax2 = nexttile; hold(ax2, 'on'); grid(ax2, 'on');
    plot(ax2, t, cmd(:,1), 'b-', 'LineWidth', 1.6, 'DisplayName', 'v [m/s]');
    plot(ax2, t, cmd(:,2), 'm-', 'LineWidth', 1.4, 'DisplayName', '\omega [rad/s]');
    xlabel(ax2, 'Time [s]'); ylabel(ax2, 'Command');
    title(ax2, 'twist\_mux Output (/cmd\_vel)');
    legend(ax2, 'Location', 'best');

    % 3. Mission FSM State
    ax3 = nexttile; grid(ax3, 'on');
    stairs(ax3, t, fsm, 'k-', 'LineWidth', 1.8);
    yticks(ax3, 0:8);
    yticklabels(ax3, {'IDLE','READY','STOPPED','ERROR','FOLLOW\_R','SWITCH\_L','FOLLOW\_L','SWITCH\_R','FINISH'});
    ylim(ax3, [-0.5, 8.5]);
    xlabel(ax3, 'Time [s]'); ylabel(ax3, 'State');
    title(ax3, '9-State Mission FSM');
end
