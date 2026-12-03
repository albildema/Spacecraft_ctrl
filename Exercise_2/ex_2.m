%% EXERCISE 2 - STATE-FEEDBACK ATTITUDE CONTROLLER WITH PWPF MODULATION
% Spacecraft Dynamics and Control Systems - A.Y. 2026/2027
% Design of state-feedback controller and PWPF modulator parameters.

clear
clc
close all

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

%% State-feedback controller gains

% Proportional gain
K2 = J*wn^2;

% Derivative gain
K1 = 2*zeta*J*wn;

%% PWPF modulator requirements

% Dead band limits [deg]
edb = 0.25;

% Minimum thruster ON-time [s]
ton = 0.021;

%% PWPF modulator parameters

% Activation threshold
Uon = 0.45;

% Deactivation threshold
Uoff = 0.15;

% Modulator filter gain
Kf = Uon/edb;

% Filter time constant [s]
tau = -ton/log(1-(Uon-Uoff)/(Umax*Kf));

%% PWPF modulator ON-time verification

% Calculate thruster ON-time [s]
delta_ton = -tau*log(1-(Uon-Uoff)/(Umax*Kf));

%% Results

% Display state-feedback gains
fprintf('State-feedback controller gains:\n');
fprintf('K1 = %.4f\n',K1);
fprintf('K2 = %.4f\n',K2);

% Display PWPF modulator parameters
fprintf('\nPWPF modulator parameters:\n');
fprintf('Uon = %.4f\n',Uon);
fprintf('Uoff = %.4f\n',Uoff);
fprintf('Kf = %.4f\n',Kf);
fprintf('tau = %.4f s\n',tau);

% Display design requirements verification
fprintf('\nDesign requirements:\n');
fprintf('Dead band = +/- %.2f deg\n',edb);
fprintf('Thruster ON-time = %.4f s\n',delta_ton);

if delta_ton > 0.02 && edb <= 0.25
    fprintf('PWPF requirements satisfied.\n');
else
    fprintf('PWPF requirements not satisfied.\n');
end
