function env = perceptionStep(gtPose, estPose, world, sensorCfg, prevTapeLost)
%PERCEPTIONSTEP FOV-aware camera lane/obstacle emulation + LocalWorldModel.
%   Mirrors optimus_perception (lane_detector + obstacle_detector + world_model_node).
%   Outputs EnvironmentState fields in odom frame.

    env = struct();
    env.progress_s = estPose(1);
    env.track_y_offset = world.track_y_offset;
    env.track_heading = world.track_heading;
    env.lane_width = world.lane_width;
    env.num_lanes = world.num_lanes;

    % Tape-end visibility check using ground-truth camera footprint
    camX = gtPose(1);
    if camX + 0.40 > world.tape_x_max
        env.tape_lost_frames = prevTapeLost + 1;
    else
        env.tape_lost_frames = 0;
    end

    % Detect obstacles inside camera FOV and max range
    halfFov = deg2rad(sensorCfg.camera_fov_deg * 0.5);
    maxRange = sensorCfg.camera_range_max;
    maxObs = 4;
    % Matrix rows: [id, x_front, length, d_center, width, lane_id, confirmed]
    obsMat = zeros(maxObs, 7);
    count = 0;

    for i = 1:numel(world.obstacles)
        obs = world.obstacles(i);
        dx = obs.x - gtPose(1);
        dy = obs.y - gtPose(2);
        dist = hypot(dx, dy);
        bearing = optimus.control.wrapToPi(atan2(dy, dx) - gtPose(3));

        inFront = (obs.x + 0.5 * obs.length) >= (gtPose(1) - 0.6);
        inFov = (dist <= maxRange) && (abs(bearing) <= halfFov || dist < 0.8);
        if inFov || (inFront && dist <= 1.2)
            count = count + 1;
            if count <= maxObs
                xFront = obs.x - 0.5 * obs.length;
                obsMat(count, :) = [obs.id, xFront, obs.length, obs.y, obs.width, obs.lane_id, 1];
            end
        end
    end
    env.obstacles = obsMat;
    env.num_obstacles = count;
end
