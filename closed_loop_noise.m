function dx = closed_loop_noise(t,x,params)

q  = x(1:3);
dq = x(4:6);
ei = x(7:9);

% Desired trajectory interpolation
qd  = interp1(params.t',params.qd',t,'linear','extrap')';
dqd = interp1(params.t',params.dqd',t,'linear','extrap')';

% --- Inject measurement noise ---
q_meas  = q  + params.sigma_q  * randn(3,1);
dq_meas = dq + params.sigma_dq * randn(3,1);

% --- Control error ---
e  = qd  - q_meas;
de = dqd - dq_meas;

ei_dot = e;

tau = params.Kp*e + params.Ki*ei + params.Kd*de;

% Saturation
tau = max(min(tau,[2;2;1]),[-2;-2;-1]);

% Clean dynamics (NO disturbance)
[M,C,G] = robot_dynamics(q,dq);
ddq = M \ (tau - C - G);

dx = [dq; ddq; ei_dot];
end
