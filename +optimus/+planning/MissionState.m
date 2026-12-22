classdef MissionState < int32
%MISSIONSTATE Enum matching optimus_interfaces/msg/MissionStatus constants.
    enumeration
        IDLE (0)
        READY (1)
        STOPPED (2)
        ERROR (3)
        FOLLOW_RIGHT (4)
        SWITCH_LEFT (5)
        FOLLOW_LEFT (6)
        SWITCH_RIGHT (7)
        FINISH (8)
    end
end
