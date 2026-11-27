function simulate_disturbance_only_ode45(controller)

load('spline_trajectory.mat','qd','dqd','t');

tspan = [t(1) t(end)];

% --- Disturbance amplitude (within Phantom Omni limits) ---
dist_amp = [0.1; 0.1; 0.05];   % Nm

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
params.dist_amp = dist_amp;

% Initial state
x0 = [qd(:,1); zeros(3,1); zeros(3,1)];

options = odeset('MaxStep',0.002);

[t_out,x_out] = ode45(@(tt,xx) closed_loop_disturbance(tt,xx,params), ...
                      tspan, x0, options);

q_hist = x_out(:,1:3)';

save(['disturbance_only_',controller,'_ode45.mat'],...
     'q_hist','t_out');

disp(['✔ Disturbance-only simulation complete: ',controller]);

end


%simulate_disturbance_only_ode45('PID')
%simulate_disturbance_only_ode45('JAYA')