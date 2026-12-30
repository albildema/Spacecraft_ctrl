%% EXERCISE 4 - HOHMANN TRANSFER WITH SLIDING MODE CONTROL
% Spacecraft Dynamics and Control Systems - A.Y. 2026/2027

clear;
clc;
close all;

%% Spacecraft and orbit parameters

m = 200;              % Chaser mass [kg]
F_max = 2;            % Maximum thrust [N]
tau = 1.2;            % Thruster time constant [s]

mu = 398600;          % Gravitational parameter [km^3/s^2]
r_t = 6378 + 5000;    % Target orbit radius [km]

omega = sqrt(mu/r_t^3);
T = 2*pi/omega;
Tfin = 2*T;

% Hill's equations: ddp = A_p*p + A_v*dp + F/m
A_p = [0 0 0; 0 -omega^2 0; 0 0 3*omega^2];
A_v = [0 0 2*omega; 0 0 0; -2*omega 0 0];

%% Initial conditions

p_0 = [-3300 0 1000];               % Position [m]
v_0 = [3/2*omega*p_0(3) 0 0];       % Free drift velocity [m/s]

%% Impulsive Hohmann transfer

x_f = -500;                         % Final position on V-bar [m]

deltaV = omega/4*p_0(3);            % Single impulse [m/s]
delta_x = 3*pi/omega*deltaV;        % Distance covered by the transfer [m]

t_1 = (x_f - delta_x - p_0(1))/v_0(1)
t_2 = t_1 + T/2

%% Open-loop maneuver

delta_ton = m*deltaV/F_max          % Thruster ON-time [s]

%% Sliding mode controller

lambda = 0.02;
sigma_max = 0.02;     % Boundary layer

%% PWPF modulator

Kf = 2;
Uon = 0.5;
Uoff = 0.4;

% Minimum thruster ON-time, it must be greater than 0.02 s
ton_min = -tau*log(1-(Uon-Uoff)/Kf)

%% Numerical simulation

out = sim('ex_sim_4');

t = out.p_ref.Time/3600;
p_ref = out.p_ref.Data;
v_ref = out.v_ref.Data;

% Requirements: steady-state error [m] and total delta v [m/s]
error_ss = max(abs(out.p.Data(t>2.5,:)-p_ref(t>2.5,:)))
deltaV_tot = out.deltaV_tot.Data(end)

%% Ideal maneuver

figure, plot(p_ref(:,1),p_ref(:,3),'LineWidth',1.3)
grid on, xlabel('V-bar [m]'), ylabel('R-bar [m]'), title('Ideal trajectory')
set(gca,'XDir','reverse','YDir','reverse')

figure, plot(t,v_ref,'LineWidth',1.3)
grid on, xlabel('Time [h]'), ylabel('Velocity [m/s]')
title('Ideal velocity'), legend('x','y','z')

%% Open-loop maneuver

figure, plot(t,out.F_ol.Data,'LineWidth',1.3)
grid on, xlabel('Time [h]'), ylabel('Force [N]')
title('Open loop - applied force'), legend('x','y','z')

figure
subplot(2,1,1), plot(t,abs(out.p_ol.Data-p_ref),'LineWidth',1.3)
grid on, ylabel('Position error [m]'), title('Open loop - ideal'), legend('x','y','z')
subplot(2,1,2), plot(t,abs(out.v_ol.Data-v_ref),'LineWidth',1.3)
grid on, xlabel('Time [h]'), ylabel('Velocity error [m/s]')

figure
subplot(2,1,1), plot(t,abs(out.p_ol_real.Data-p_ref),'LineWidth',1.3)
grid on, ylabel('Position error [m]'), title('Open loop - with disturbances'), legend('x','y','z')
subplot(2,1,2), plot(t,abs(out.v_ol_real.Data-v_ref),'LineWidth',1.3)
grid on, xlabel('Time [h]'), ylabel('Velocity error [m/s]')

%% Closed-loop maneuver

figure
subplot(2,1,1), plot(t,abs(out.p.Data-p_ref),'LineWidth',1.3)
grid on, ylabel('Position error [m]'), title('Closed loop - with disturbances'), legend('x','y','z')
subplot(2,1,2), plot(t,abs(out.v.Data-v_ref),'LineWidth',1.3)
grid on, xlabel('Time [h]'), ylabel('Velocity error [m/s]')

figure
axes_names = 'xyz';
for i = 1:3
    subplot(3,1,i), plot(out.F.Time/3600,out.F.Data(:,i),t,out.u.Data(:,i),'LineWidth',1)
    grid on, ylabel([axes_names(i) '-axis [N]'])
end
xlabel('Time [h]'), legend('Applied force','Control input')
subplot(3,1,1), title('Closed loop - control action')
