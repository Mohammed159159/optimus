function world = createWorld(task)
%CREATEWORLD Create Task 1 or Task 2 track and obstacle definitions.
%   Exact coordinates match optimus_simulation/worlds/task1_world.sdf & task2_world.sdf.

    if nargin < 1
        task = 2;
    end

    world = struct();
    world.task = task;
    world.track_length_m = 10.0;
    world.lane_width = 0.40;
    world.tape_width = 0.020;
    world.tape_x_min = -0.50;
    world.tape_x_max = 10.50;
    world.finish_x = 10.00;
    world.track_y_offset = 0.0;
    world.track_heading = 0.0;

    if task == 1
        world.num_lanes = 1;
        world.outer_tapes_y = [-0.20, 0.20];
        world.center_tapes_y = [];
        world.obstacles = struct('id', {}, 'x', {}, 'y', {}, 'length', {}, ...
                                 'width', {}, 'height', {}, 'lane_id', {});
    elseif task == 2
        world.num_lanes = 2;
        world.outer_tapes_y = [-0.20, 0.60];
        world.center_tapes_y = [0.20];
        % Matches task2_world.sdf:
        %   obstacle_1_box: center (4.0, 0.0), size (0.24, 0.22, 0.25) -> Right lane (1)
        %   obstacle_2_bag: center (8.0, 0.40), size (0.26, 0.22, 0.28) -> Left lane (2)
        world.obstacles = [
            struct('id', 1, 'x', 4.0, 'y', 0.00, 'length', 0.24, 'width', 0.22, 'height', 0.25, 'lane_id', 1)
            struct('id', 2, 'x', 8.0, 'y', 0.40, 'length', 0.26, 'width', 0.22, 'height', 0.28, 'lane_id', 2)
        ];
    else
        error('optimus:world:InvalidTask', 'Task must be 1 or 2 (got %g).', task);
    end
end
