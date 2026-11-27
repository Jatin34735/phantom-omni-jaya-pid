function [M, C, G] = robot_dynamics(q, dq)
% ROBOT_DYNAMICS – Phantom Omni (3-DOF)

    persistent M_fun C_fun G_fun

    if isempty(M_fun)
        load('phantom_omni_dynamics.mat','M_fun','C_fun','G_fun');
    end

    q1 = q(1); q2 = q(2); q3 = q(3);
    dq1 = dq(1); dq2 = dq(2); dq3 = dq(3);

    M = M_fun(q1,q2,q3);
    C = C_fun(q1,q2,q3,dq1,dq2,dq3);
    G = G_fun(q1,q2,q3);
end
