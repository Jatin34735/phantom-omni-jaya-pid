function q = ik_phantom_omni(p)
% IK for Phantom Omni (3-DOF, position only)
% p = [x; y; z] in meters
% q = [q1; q2; q3] in radians

    %% Link lengths (Phantom Omni)
    L1 = 0.135;
    L2 = 0.135;
    L3 = 0.170;

    x = p(1);
    y = p(2);
    z = p(3);

    %% Joint 1 (base yaw)
    q1 = atan2(y, x);

    %% Reduce to planar 2R problem
    r  = sqrt(x^2 + y^2);
    zp = z - L1;

    %% Check reachability
    D = (r^2 + zp^2 - L2^2 - L3^2) / (2*L2*L3);

    if abs(D) > 1
        error('Target position is outside Phantom Omni workspace');
    end

    %% Joint 3 (elbow-down configuration)
    q3 = atan2(-sqrt(1 - D^2), D);

    %% Joint 2
    q2 = atan2(zp, r) - atan2(L3*sin(q3), L2 + L3*cos(q3));

    %% Output
    q = [q1; q2; q3];
end



