%% EXERCISE 1 - RIGID BODY DYNAMICS WITH QUATERNIONS
% Spacecraft Dynamics and Control Systems - A.Y. 2026/2027
% Implementation of rigid body equations of motion in MATLAB.

clear;
clc;
close all;

%% Spacecraft parameters

% Inertia matrix [kg*m^2]
I = [10  0   0;
      0 15   0;
      0  0  20];

% External torque in body frame [N*m]
M_B = [0; 0; 0];

% Initial angular velocity [rad/s]
omega_B_0 = [0; 0.1; 0.2];

% Initial quaternion [q0; q1; q2; q3]
q_0 = [0.5; 0.5; 0.5; 0.5];

% Normalize initial quaternion
q_0 = q_0 / norm(q_0);

% Initial state vector
x_0 = [omega_B_0; q_0];

%% Numerical integration

% Simulation time [s]
t_span = [0 60];

% ODE45 integration
options = odeset('RelTol',1e-9,'AbsTol',1e-11);

[t,x] = ode45(@(t,x) equationsOfMotion(t,x,I,M_B), ...
              t_span,x_0,options);

%% Extract state variables

% Angular velocity components [rad/s]
omega_B = x(:,1:3);

% Quaternion components
q = x(:,4:7);

%% Euler rotation matrix L_BI

N = length(t);
L_BI = zeros(3,3,N);

for k = 1:N

    q0 = q(k,1);
    qv = q(k,2:4)';

    % Skew-symmetric quaternion matrix
    Q = [  0    -qv(3)  qv(2);
          qv(3)   0    -qv(1);
         -qv(2) qv(1)    0  ];

    % Body-to-inertial rotation matrix
    L_BI(:,:,k) = (q0^2-qv'*qv)*eye(3) ...
                  + 2*qv*qv' - 2*q0*Q;
end

%% Quaternion error

% Quaternion norm constraint error
q_error = sum(q.^2,2)-1;

%% Angular momentum

% Angular momentum in body frame [N*m*s]
h_B = (I*omega_B')';

% Angular momentum in inertial frame [N*m*s]
h_I = zeros(N,3);

for k = 1:N
    h_I(k,:) = (L_BI(:,:,k)*h_B(k,:)')';
end

% Angular momentum magnitude
h_mod = sqrt(sum(h_B.^2,2));

%% Rotational kinetic energy

% Kinetic energy [J]
kin_energy = 0.5*sum((omega_B*I).*omega_B,2);

%% Results plots

% Angular velocity components
figure, plot(t,omega_B,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Angular velocity [rad/s]')
title('Angular velocity components'), legend('\omega_1','\omega_2','\omega_3');

% Quaternion components
figure, plot(t,q,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Quaternion components')
title('Quaternion evolution'), legend('q_0','q_1','q_2','q_3');

% Quaternion error
figure, plot(t,q_error,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Quaternion error')
title('Quaternion norm error')

% Angular momentum magnitude
figure, plot(t,h_mod,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Angular momentum [kg m^2/s]')
title('Angular momentum magnitude')

% Angular momentum components in inertial frame
figure, plot(t,h_I,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Angular momentum [kg m^2/s]');
title('Angular momentum in inertial frame'), legend('h_1','h_2','h_3')

% Rotational kinetic energy
figure, plot(t,kin_energy,'LineWidth',1.3)
grid on, xlabel('Time [s]'), ylabel('Kinetic energy [J]')
title('Rotational kinetic energy')

%% Equations of motion

function dx = equationsOfMotion(~,x,I,M_B)

    % Extract state variables
    omega_B = x(1:3);
    q0 = x(4);
    qv = x(5:7);

    % Euler rotational equation
    omega_B_dot = I \ (M_B-cross(omega_B,I*omega_B));

    % Quaternion differential equations
    q0_dot = -0.5*dot(omega_B,qv);

    qv_dot = 0.5*(q0*omega_B-cross(omega_B,qv));

    % State derivative
    dx = [omega_B_dot; q0_dot; qv_dot];

end
