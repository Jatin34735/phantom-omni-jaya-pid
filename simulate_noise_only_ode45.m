function simulate_noise_only_ode45(controller)

load('spline_trajectory.mat','qd','dqd','t');

tspan = [t(1) t(end)];

% --- Noise levels ---
sigma_q  = 0.002;   % position noise (rad)
sigma_dq = 0.01;    % velocity noise (rad/s)

% --- Load controller gains ---
switch controller

    case 'PID'
        load('pid_results_phantom_omni.mat','Kp','Ki','Kd');

    case 'JAYA'
        load('jaya_results_ode45.mat','Kp_val','Ki_val','Kd_val');
        Kp = Kp_val*eye(3);
        Ki = Ki_val*eye(3);
        Kd = Kd_val*eye(3);
end

params.qd  = qd;
params.dqd = dqd;
params.t   = t;
params.Kp  = Kp;
params.Ki  = Ki;
params.Kd  = Kd;
params.sigma_q  = sigma_q;
params.sigma_dq = sigma_dq;

% Initial state [q dq integral_error]
x0 = [qd(:,1); zeros(3,1); zeros(3,1)];

% Limit solver step to avoid huge data
options = odeset('MaxStep',0.002);

[t_out,x_out] = ode45(@(tt,xx) closed_loop_noise(tt,xx,params), ...
                      tspan, x0, options);

q_hist = x_out(:,1:3)';

save(['noise_only_',controller,'_ode45.mat'],...
     'q_hist','t_out');

disp(['✔ Noise-only simulation complete: ',controller]);

end
%simulate_noise_only_ode45('PID')
%simulate_noise_only_ode45('JAYA')
