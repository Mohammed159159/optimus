function fig = show_camera_snapshots(results)
%SHOW_CAMERA_SNAPSHOTS Render synthetic RGB-D camera views + pixel detections.
%   Shows what the robot's onboard URDF camera actually sees at 4 key moments:
%   start, approaching obstacle 1, mid lane-switch, and approaching obstacle 2.

    cfg = results.cfg;
    gt = results.gt;
    n = size(gt, 1);
    sampleXs = [0.2, 2.3, 4.0, 6.2];
    idxs = zeros(1, numel(sampleXs));
    for k = 1:numel(sampleXs)
        [~, idxs(k)] = min(abs(gt(:,1) - sampleXs(k)));
    end
    idxs = min(max(idxs, 1), n);

    fig = figure('Name', 'Optimus Synthetic RGB-D Camera & Pixel Detections', ...
                 'Color', 'w', 'Position', [120 100 1200 560]);
    tl = tiledlayout(2, numel(idxs), 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('Onboard Camera View (x=%.2f m, z=%.2f m, pitch=%.1f°) — RGB + Depth Pixel Detection', ...
        cfg.robot.camera_x, cfg.robot.camera_z, rad2deg(cfg.robot.camera_pitch_rad)), 'FontWeight', 'bold');

    for k = 1:numel(idxs)
        pose = gt(idxs(k), 1:3);
        [rgb, depth, det] = optimus.perception.cameraRenderAndDetect(pose, cfg.robot, cfg.world);

        ax1 = nexttile(k);
        image(ax1, rgb); axis(ax1, 'image'); axis(ax1, 'off'); hold(ax1, 'on');
        if det.obstacle_detected && ~isempty(det.obs_bbox)
            rectangle(ax1, 'Position', det.obs_bbox, 'EdgeColor', 'g', 'LineWidth', 1.8);
            plot(ax1, det.obs_centroid_px(1), det.obs_centroid_px(2), 'r+', 'MarkerSize', 10, 'LineWidth', 1.8);
            title(ax1, sprintf('x=%.2f m | OBS %.2f m', pose(1), det.obs_range_m), 'FontSize', 9);
        else
            title(ax1, sprintf('x=%.2f m | CLEAR', pose(1)), 'FontSize', 9);
        end

        ax2 = nexttile(k + numel(idxs));
        imagesc(ax2, depth, [0 4.5]); axis(ax2, 'image'); axis(ax2, 'off');
        colormap(ax2, turbo);
        title(ax2, sprintf('Depth | tape px=%d', det.lane_pixel_count), 'FontSize', 9);
    end
end
