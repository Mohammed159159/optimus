classdef TrajectoryMode < int32
%TRAJECTORYMODE Enum matching optimus_interfaces/msg/LocalTrajectory constants.
    enumeration
        STOP (0)
        LANE_KEEP (1)
        SWITCH_LEFT (2)
        SWITCH_RIGHT (3)
        FINISH (4)
    end
end
