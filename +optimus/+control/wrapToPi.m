function a = wrapToPi(angle)
%WRAPTOPI Wrap angle in radians to [-pi, pi].
    a = atan2(sin(angle), cos(angle));
end
