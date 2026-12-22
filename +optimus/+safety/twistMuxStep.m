function [v_out, omega_out, sourceId] = twistMuxStep(estopActive, useTeleop, vTeleop, omTeleop, vNav, omNav)
%TWISTMUXSTEP Sole /cmd_vel owner arbitrating estop (255) > teleop (100) > nav (10).
%   sourceId: 0 = estop, 1 = teleop, 2 = nav

    if estopActive
        v_out = 0.0;
        omega_out = 0.0;
        sourceId = 0;
    elseif useTeleop
        v_out = vTeleop;
        omega_out = omTeleop;
        sourceId = 1;
    else
        v_out = vNav;
        omega_out = omNav;
        sourceId = 2;
    end
end
