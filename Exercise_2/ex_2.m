%% EXERCISE 2 - STATE-FEEDBACK ATTITUDE CONTROLLER WITH PWPF MODULATION
% Spacecraft Dynamics and Control Systems - A.Y. 2026/2027
% Design of state-feedback controller and PWPF modulator parameters.

clear;
clc;
close all;

%% Spacecraft parameters

% Moment of inertia [kg*m^2]
J = 10;

% Natural frequency [rad/s]
wn = 0.2;

% Damping ratio
zeta = 1.5;

% Maximum control torque [N*m]
Umax = 2;

% Initial attitude angle [deg]
theta_0 = 0;

% Desired attitude angle [deg]
theta_des = 30;

% Convert angles to radians for numerical simulation
theta_0 = deg2rad(theta_0);
theta_des = deg2rad(theta_des);

%% State-feedback controller gains

% Proportional gain
K2 = J*wn^2;

% Derivative gain
K1 = 2*zeta*J*wn;

%% PWPF modulator requirements

% Dead band limits [deg]
edb_deg = 0.25;

% Convert dead band to radians
edb = deg2rad(edb_deg);

% Minimum thruster ON-time [s]
ton = 0.021;

%% PWPF modulator parameters

% Activation threshold
Uon = 0.45;

% Deactivation threshold
Uoff = 0.15;

% Modulator filter gain
k = Uon/edb;

% Filter time constant [s]
tao = -ton/log(1-(Uon-Uoff)/(Umax*k));

%% PWPF modulator ON-time verification

% Calculate thruster ON-time [s]
delta_ton = -tao*log(1-(Uon-Uoff)/(Umax*k));

%% Results

% Display state-feedback gains
fprintf('State-feedback controller gains:\n');
fprintf('K1 = %.4f\n',K1);
fprintf('K2 = %.4f\n',K2);

% Display PWPF modulator parameters
fprintf('\nPWPF modulator parameters:\n');
fprintf('Uon = %.4f\n',Uon);
fprintf('Uoff = %.4f\n',Uoff);
fprintf('k = %.4f\n',k);
fprintf('tao = %.4f s\n',tao);

% Display design requirements verification
fprintf('\nDesign requirements:\n');
fprintf('Dead band = +/- %.2f deg\n',edb_deg);
fprintf('Thruster ON-time = %.4f s\n',delta_ton);

if delta_ton > 0.02 && edb <= deg2rad(0.25)
    fprintf('PWPF requirements satisfied.\n');
else
    fprintf('PWPF requirements not satisfied.\n');
end

%% Numerical simulation

% Run Simulink model
out = sim('ex_sim_2.slx');

%% Torque results plots

% Control torque [N*m]
figure;
plot(out.M.Time,out.M.Data,'LineWidth',1.3)
grid on;
xlabel('Time [s]');
ylabel('Control torque [N*m]');
title('Control torque');

% Applied torque [N*m]
figure;
plot(out.M_star.Time,out.M_star.Data,'LineWidth',1.3)
grid on;
xlabel('Time [s]');
ylabel('Applied torque [N*m]');
title('Applied torque');
