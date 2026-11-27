clc; clear; close all;

%% =========================================================
%  PHANTOM OMNI – EQUATIONS OF MOTION (SYMBOLIC → NUMERIC)
%  3-DOF spatial manipulator (Z–Y–Y)
% =========================================================

%% ---------- Physical parameters (Phantom Omni) ----------
L1 = 0.135;   % m
L2 = 0.135;   % m
L3 = 0.170;   % m

m1 = 0.150;   % kg
m2 = 0.100;   % kg
m3 = 0.050;   % kg

g  = 9.81;

lc1 = L1/2;
lc2 = L2/2;
lc3 = L3/2;

I1 = (1/12)*m1*L1^2;
I2 = (1/12)*m2*L2^2;
I3 = (1/12)*m3*L3^2;

%% ---------- Symbolic variables ----------
syms q1 q2 q3 dq1 dq2 dq3 ddq1 ddq2 ddq3 real

q   = [q1; q2; q3];
dq  = [dq1; dq2; dq3];
ddq = [ddq1; ddq2; ddq3];

%% ---------- DH transformation ----------
DH = @(a,alpha,d,theta) ...
[ cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
  sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
  0,           sin(alpha),             cos(alpha),            d;
  0,           0,                      0,                     1 ];

%% ---------- Forward kinematics ----------
T01 = DH(0,  pi/2, L1, q1);
T12 = DH(L2, 0,    0,  q2);
T23 = DH(L3, 0,    0,  q3);

T02 = simplify(T01*T12);
T03 = simplify(T02*T23);

%% ---------- Center of mass positions ----------
T01c = DH(0,  pi/2, lc1, q1);
T12c = DH(lc2,0,    0,   q2);
T23c = DH(lc3,0,    0,   q3);

T02c = simplify(T01*T12c);
T03c = simplify(T02*T23c);

p1 = T01c(1:3,4);
p2 = T02c(1:3,4);
p3 = T03c(1:3,4);

%% ---------- Jacobians (linear velocity only) ----------
Jv1 = jacobian(p1, q);
Jv2 = jacobian(p2, q);
Jv3 = jacobian(p3, q);

%% ---------- Kinetic Energy ----------
T = 0.5*m1*(Jv1*dq).'*(Jv1*dq) + ...
    0.5*m2*(Jv2*dq).'*(Jv2*dq) + ...
    0.5*m3*(Jv3*dq).'*(Jv3*dq) + ...
    0.5*I1*dq1^2 + ...
    0.5*I2*dq2^2 + ...
    0.5*I3*dq3^2;

%% ---------- Potential Energy ----------
V = m1*g*p1(3) + m2*g*p2(3) + m3*g*p3(3);

%% ---------- Lagrangian ----------
L = T - V;

%% ---------- Euler–Lagrange equations ----------
dLdq  = jacobian(L, q).';
dLdqd = jacobian(L, dq).';

ddt_dLdqd = jacobian(dLdqd, [q; dq]) * [dq; ddq];

tau = simplify(ddt_dLdqd - dLdq);

%% ---------- Extract M(q), C(q,dq), G(q) ----------
M = simplify(jacobian(tau, ddq));
G = simplify(subs(tau, [dq; ddq], zeros(6,1)));
C = simplify(tau - M*ddq - G);

%% ---------- Convert to numeric MATLAB functions ----------
M_fun = matlabFunction(M, 'Vars', {q1,q2,q3});
C_fun = matlabFunction(C, 'Vars', {q1,q2,q3,dq1,dq2,dq3});
G_fun = matlabFunction(G, 'Vars', {q1,q2,q3});

save('phantom_omni_dynamics.mat','M_fun','C_fun','G_fun');

disp('✔ Phantom Omni equations of motion generated and saved.');
