%% EXERCISE 3 - LQR SPACECRAFT ATTITUDE CONTROL WITH REACTION WHEELS
% Spacecraft Dynamics and Control Systems - A.Y. 2026/2027

clear;
clc;
close all;

%% Spacecraft parameters

% Inertia matrix [kg*m^2]
J = diag([15 19 25]);

% Initial angular velocity [rad/s]
omega_0 = [0 0 0];

% Initial Euler angles [rad]
phi = deg2rad(40);
theta = deg2rad(-30);
psi = deg2rad(20);

% Initial quaternion [qs qx qy qz] (slide 7)
q_0 = [cos(phi/2)*cos(theta/2)*cos(psi/2)-sin(phi/2)*sin(theta/2)*sin(psi/2), ...
       sin(phi/2)*cos(theta/2)*cos(psi/2)+cos(phi/2)*sin(theta/2)*sin(psi/2), ...
       cos(phi/2)*sin(theta/2)*cos(psi/2)-sin(phi/2)*cos(theta/2)*sin(psi/2), ...
       cos(phi/2)*cos(theta/2)*sin(psi/2)+sin(phi/2)*sin(theta/2)*cos(psi/2)];

%% Reaction wheels

tau_max = 0.005;      % Maximum torque [N*m]
h_max = 0.12;         % Maximum angular momentum [kg*m^2/s]

% Pyramid configuration (alpha = 0 deg, beta = 30 deg)
beta = deg2rad(30);

Z = [cos(beta)     0      -cos(beta)     0;
         0     cos(beta)       0     -cos(beta);
     sin(beta) sin(beta)   sin(beta)  sin(beta)];

inv_Z = pinv(Z);

%% LQR controller

A = [zeros(3) eye(3);
     zeros(3) zeros(3)];

B = [zeros(3);
     inv(J)];

% Maximum values used for the weights
angle_max = deg2rad(40);
omega_max = 0.01;
u_max = [2*cos(beta) 2*cos(beta) 4*sin(beta)]*tau_max;

Q = diag([1 1 1 0 0 0]/angle_max^2 + [0 0 0 1 1 1]/omega_max^2);
R = diag(1./u_max.^2);

K = -lqr(A,B,Q,R)

%% Numerical simulation

out = sim('ex_sim_3');

t = out.EulAngles.Time;
EulAngles = squeeze(out.EulAngles.Data);

% Maximum error at steady state [deg]
error_ss = max(abs(EulAngles(:,t>=500)),[],2)

%% Results plots

% Euler angles
figure, plot(t,EulAngles,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Euler angles [deg]')
title('Euler angles - maneuver'), legend('\phi','\theta','\psi')

figure, plot(t,EulAngles,'LineWidth',1.3), yline([-0.5 0.5],'--r')
grid on, xlabel('Time [s]'), ylabel('Euler angles [deg]')
title('Euler angles - steady state'), legend('\phi','\theta','\psi')
xlim([500 1500]), ylim([-0.6 0.6])

% Angular velocity
figure, plot(t,squeeze(out.Omega.Data),'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Angular velocity [rad/s]')
title('Angular velocity'), legend('\omega_x','\omega_y','\omega_z')

% Applied torque
figure, plot(t,squeeze(out.tau_body.Data),'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Torque [N*m]')
title('Applied torque - body'), legend('\tau_x','\tau_y','\tau_z')

figure, plot(t,squeeze(out.tau_wheels.Data),'LineWidth',1.3), yline([-tau_max tau_max],'--r')
grid on, xlabel('Time [s]'), ylabel('Torque [N*m]')
title('Applied torque - wheels'), legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4')

% Angular momentum stored in the wheels
figure, plot(t,squeeze(out.h_body.Data),'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Angular momentum [N*m*s]')
title('Wheel angular momentum - body'), legend('h_x','h_y','h_z')

figure, plot(t,squeeze(out.h_wheels.Data),'LineWidth',1.3), yline([-h_max h_max],'--r')
grid on, xlabel('Time [s]'), ylabel('Angular momentum [N*m*s]')
title('Wheel angular momentum - wheels'), legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4')
