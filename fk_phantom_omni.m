function p = fk_phantom_omni(q)
% FK for Phantom Omni (position only)

    L1 = 0.135;
    L2 = 0.135;
    L3 = 0.170;

    q1 = q(1);
    q2 = q(2);
    q3 = q(3);

    r = L2*cos(q2) + L3*cos(q2 + q3);

    x = r*cos(q1);
    y = r*sin(q1);
    z = L1 + L2*sin(q2) + L3*sin(q2 + q3);

    p = [x; y; z];
end

