function [rgb, depth, det] = cameraRenderAndDetect(pose, robot, world, camCfg)
%CAMERARENDERANDDETECT Synthetic pinhole RGB-D camera + pixel-based detector.
%   Renders a front-facing RGB + Depth image from the URDF camera mount
%   (camera_x, camera_z, camera_pitch_rad), then detects:
%     - Black lane tapes by brightness thresholding (mirrors lane_detector)
%     - Obstacles by depth-ROI thresholding & centroiding (mirrors threshold_centroid.py)
%
%   Usage:
%       [rgb, depth, det] = optimus.perception.cameraRenderAndDetect(pose, cfg.robot, cfg.world)

    if nargin < 4 || isempty(camCfg)
        camCfg.width = 96;
        camCfg.height = 72;
        camCfg.fov_h_deg = 70.0;
        camCfg.range_max = 4.0;
        camCfg.dark_thresh = 0.25;
        camCfg.obs_depth_max = 3.2;
    end

    W = camCfg.width;
    H = camCfg.height;
    fovH = deg2rad(camCfg.fov_h_deg);
    fx = (W * 0.5) / tan(fovH * 0.5);
    fy = fx;
    cx = (W + 1) * 0.5;
    cy = (H + 1) * 0.5;

    % Camera pose in world frame (from URDF mount)
    rx = pose(1); ry = pose(2); rth = pose(3);
    ct = cos(rth); st = sin(rth);
    camX = rx + ct * robot.camera_x;
    camY = ry + st * robot.camera_x;
    camZ = robot.camera_z;
    pitch = robot.camera_pitch_rad; % downward tilt (+pitch noses down toward ground)
    cp = cos(pitch); sp = sin(pitch);

    % Build ray directions in optical frame -> world frame (REP-103)
    [uGrid, vGrid] = meshgrid(1:W, 1:H);
    xOpt = (uGrid - cx) / fx;     % right
    yOpt = (vGrid - cy) / fy;     % down
    zOpt = ones(H, W);            % forward

    % Camera frame (+x fwd, +y left, +z up)
    xCam = zOpt;
    yCam = -xOpt;
    zCam = -yOpt;

    % Pitch downward around +y axis
    xPitch =  cp * xCam + sp * zCam;
    yPitch =  yCam;
    zPitch = -sp * xCam + cp * zCam;

    % Rotate by robot yaw
    dX = ct * xPitch - st * yPitch;
    dY = st * xPitch + ct * yPitch;
    dZ = zPitch;

    % Initialize sky/background
    rgb = repmat(reshape([0.85, 0.90, 0.95], 1, 1, 3), H, W);
    depth = inf(H, W);

    % 1. Intersect ground plane (z = 0)
    groundMask = dZ < -1e-4;
    tGround = -camZ ./ dZ;
    validG = groundMask & (tGround > 0.05) & (tGround <= camCfg.range_max * 1.5);
    depth(validG) = tGround(validG);

    gX = camX + tGround .* dX;
    gY = camY + tGround .* dY;

    % Paint indoor floor
    floorCol = [0.86, 0.86, 0.84];
    for c = 1:3
        ch = rgb(:, :, c);
        ch(validG) = floorCol(c);
        rgb(:, :, c) = ch;
    end

    % Paint black lane tapes on ground plane
    tapeHalf = 0.5 * world.tape_width;
    inTapeX = validG & (gX >= world.tape_x_min) & (gX <= world.tape_x_max);
    tapeMask = false(H, W);
    allTapes = [world.outer_tapes_y, world.center_tapes_y];
    for k = 1:numel(allTapes)
        tapeMask = tapeMask | (inTapeX & (abs(gY - allTapes(k)) <= tapeHalf));
    end
    for c = 1:3
        ch = rgb(:, :, c);
        ch(tapeMask) = 0.04;
        rgb(:, :, c) = ch;
    end

    % 2. Ray-AABB intersection for obstacles (exact SDF boxes)
    obsColors = [0.72 0.54 0.34; 0.22 0.24 0.28; 0.75 0.25 0.20; 0.25 0.45 0.75];
    for i = 1:numel(world.obstacles)
        o = world.obstacles(i);
        bMin = [o.x - 0.5*o.length, o.y - 0.5*o.width, 0.0];
        bMax = [o.x + 0.5*o.length, o.y + 0.5*o.width, o.height];
        tHit = rayBoxIntersect(camX, camY, camZ, dX, dY, dZ, bMin, bMax);
        hitMask = (tHit > 0.05) & (tHit < depth) & (tHit <= camCfg.range_max * 1.5);
        if any(hitMask(:))
            depth(hitMask) = tHit(hitMask);
            col = obsColors(mod(i-1, size(obsColors, 1)) + 1, :);
            for c = 1:3
                ch = rgb(:, :, c);
                ch(hitMask) = col(c);
                rgb(:, :, c) = ch;
            end
        end
    end

    % 3. Pixel-based Lane-Tape Detection (brightness threshold in lower ROI)
    gray = 0.299 * rgb(:,:,1) + 0.587 * rgb(:,:,2) + 0.114 * rgb(:,:,3);
    roiRows = round(H * 0.55):H;
    lanePixels = gray(roiRows, :) < camCfg.dark_thresh;
    det = struct();
    det.lane_pixel_count = sum(lanePixels(:));
    det.tape_visible = det.lane_pixel_count >= 12;

    % 4. Pixel-based Obstacle Detection (depth-ROI thresholding & centroid)
    obsRoiRows = round(H * 0.20):round(H * 0.85);
    dRoi = depth(obsRoiRows, :);
    % Exclude ground pixels by checking height above floor (zHit > 0.04 m)
    zHit = camZ + depth .* dZ;
    obsMask = (depth > 0.15) & (depth <= camCfg.obs_depth_max) & (zHit > 0.04) & (zHit < 0.60);
    obsMaskRoi = obsMask(obsRoiRows, :);
    det.obstacle_detected = sum(obsMaskRoi(:)) >= 8;
    det.obstacle_mask = obsMask;
    det.lane_mask = false(H, W);
    det.lane_mask(roiRows, :) = lanePixels;

    if det.obstacle_detected
        [rr, cc] = find(obsMaskRoi);
        det.obs_centroid_px = [mean(cc), mean(rr) + obsRoiRows(1) - 1];
        dVals = dRoi(obsMaskRoi);
        det.obs_range_m = median(dVals);
        det.obs_bearing_rad = -atan2(det.obs_centroid_px(1) - cx, fx);
        det.obs_world_x = camX + det.obs_range_m * cos(rth + det.obs_bearing_rad);
        det.obs_world_y = camY + det.obs_range_m * sin(rth + det.obs_bearing_rad);
        det.obs_bbox = [min(cc), min(rr)+obsRoiRows(1)-1, max(cc)-min(cc)+1, max(rr)-min(rr)+1];
    else
        det.obs_centroid_px = [NaN, NaN];
        det.obs_range_m = inf;
        det.obs_bearing_rad = 0.0;
        det.obs_world_x = NaN;
        det.obs_world_y = NaN;
        det.obs_bbox = [];
    end

    % Clamp infinite depth for visualization
    depth(~isfinite(depth)) = camCfg.range_max * 1.5;
end

function tHit = rayBoxIntersect(ox, oy, oz, dx, dy, dz, bMin, bMax)
    invX = 1.0 ./ (dx + 1e-12);
    invY = 1.0 ./ (dy + 1e-12);
    invZ = 1.0 ./ (dz + 1e-12);

    tx1 = (bMin(1) - ox) .* invX; tx2 = (bMax(1) - ox) .* invX;
    ty1 = (bMin(2) - oy) .* invY; ty2 = (bMax(2) - oy) .* invY;
    tz1 = (bMin(3) - oz) .* invZ; tz2 = (bMax(3) - oz) .* invZ;

    tmin = max(max(min(tx1, tx2), min(ty1, ty2)), min(tz1, tz2));
    tmax = min(min(max(tx1, tx2), max(ty1, ty2)), max(tz1, tz2));

    tHit = inf(size(dx));
    hit = (tmax >= max(tmin, 0.0));
    tHit(hit) = tmin(hit);
end
