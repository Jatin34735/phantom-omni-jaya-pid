function dx = closed_loop_disturbance(t,x,params)

q  = x(1:3);
dq = x(4:6);
ei = x(7:9);

% Desired trajectory
qd  = interp1(params.t',params.qd',t,'linear','extrap')';
dqd = interp1(params.t',params.dqd',t,'linear','extrap')';

% Clean measurement (NO noise)
e  = qd  - q;
de = dqd - dq;

ei_dot = e;

tau = params.Kp*e + params.Ki*ei + params.Kd*de;

% --- Add disturbance torque ---
% tau_dist = params.dist_amp .* sin(2*pi*t);

tau_dist = zeros(3,1);

if t >= 1 && t <= 3
    tau_dist = params.dist_amp .* sin(2*pi*t);
end

tau = tau + tau_dist;



tau = tau + tau_dist;

% Saturation
tau = max(min(tau,[2;2;1]),[-2;-2;-1]);

% Dynamics
[M,C,G] = robot_dynamics(q,dq);
ddq = M \ (tau - C - G);

dx = [dq; ddq; ei_dot];
end
