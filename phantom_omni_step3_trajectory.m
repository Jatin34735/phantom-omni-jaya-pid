clc; clear all;
%  STEP-3: 8-WAYPOINT SMOOTH SPLINE TRAJECTORY

%% ---------- USER SETTINGS ----------
T_total = 4;      % total motion time (s)
dt      = 0.002;  % simulation time step

%% ---------- 8 CARTESIAN WAYPOINTS (meters) ----------
% Each column is [x; y; z]
P = [ ...
    0.12   0.14   0.16   0.18   0.16   0.14   0.12   0.10;
    0.00   0.02   0.04   0.06   0.08   0.10   0.08   0.06;
    0.10   0.12   0.15   0.18   0.20   0.18   0.15   0.12 ];

n_wp = size(P,2);

%% ---------- CONVERT WAYPOINTS TO JOINT SPACE ----------
Q_wp = zeros(3,n_wp);

for i = 1:n_wp
    Q_wp(:,i) = ik_phantom_omni(P(:,i));
end

%% ---------- WAYPOINT TIMES ----------
t_wp = linspace(0, T_total, n_wp);

%% ---------- TIME VECTOR ----------
t = 0:dt:T_total;

%% ---------- SPLINE TRAJECTORY GENERATION ----------
qd   = zeros(3,length(t));
dqd  = zeros(3,length(t));
ddqd = zeros(3,length(t));

for i = 1:3
    pp = spline(t_wp, Q_wp(i,:));   % cubic spline
    qd(i,:)   = ppval(pp, t);
    dqd(i,:)  = ppval(fnder(pp,1), t);
    ddqd(i,:) = ppval(fnder(pp,2), t);
end

%% ---------- SAVE TRAJECTORY (FOR PID & JAYA) ----------
save('spline_trajectory.mat', ...
     'qd','dqd','ddqd','t','P','Q_wp','t_wp');

disp('✔ Phantom Omni 8-waypoint spline trajectory generated and saved.');

%% =========================================================
%  SANITY CHECK PLOTS
% =========================================================

%% ---------- JOINT TRAJECTORIES ----------
figure;
plot(t, qd','LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Joint angle (rad)');
legend('q1','q2','q3');
title('Joint-Space Spline Trajectory');

%% ---------- JOINT VELOCITIES ----------
figure;
plot(t, dqd','LineWidth',1.5);
grid on;
xlabel('Time (s)');
ylabel('Joint velocity (rad/s)');
legend('dq1','dq2','dq3');
title('Joint Velocities (Smooth, Non-Zero at Waypoints)');

%% ---------- CARTESIAN TRAJECTORY VERIFICATION ----------
P_traj = zeros(3,length(t));
for k = 1:length(t)
    P_traj(:,k) = fk_phantom_omni(qd(:,k));
end

figure;
plot3(P_traj(1,:),P_traj(2,:),P_traj(3,:), ...
      'b','LineWidth',2); hold on
plot3(P(1,:),P(2,:),P(3,:), ...
      'ro','MarkerSize',6,'MarkerFaceColor','r');
grid on; axis equal;
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
legend('Spline Path','Waypoints');
title('End-Effector Cartesian Trajectory');
view(45,30);
