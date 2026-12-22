function [e_y, e_psi, bestIdx] = computeTrackingError(pose, pts, nPts)
%COMPUTETRACKINGERROR Spatially closest trajectory error in REP-103 path frame.
%   Mirrors optimus_control/include/optimus_control/tracker_base.hpp:
%     e_y   = -sin(theta_r) * (x - x_r) + cos(theta_r) * (y - y_r)
%     e_psi = wrapToPi(theta - theta_r)

    if nPts <= 0
        e_y = 0.0;
        e_psi = 0.0;
        bestIdx = 1;
        return;
    end

    dx = pose(1) - pts(1:nPts, 1);
    dy = pose(2) - pts(1:nPts, 2);
    [~, bestIdx] = min(dx.^2 + dy.^2);

    xr = pts(bestIdx, 1);
    yr = pts(bestIdx, 2);
    thr = pts(bestIdx, 3);

    e_y = -sin(thr) * (pose(1) - xr) + cos(thr) * (pose(2) - yr);
    e_psi = optimus.control.wrapToPi(pose(3) - thr);
end
