%% EXERCISE 3 - LQR SPACECRAFT ATTITUDE CONTROL WITH FOUR REACTION WHEELS
% Spacecraft Dynamics and Control Systems - A.Y. 2026/2027
%
% MATLAB reference model for the later Simulink implementation.
% Course conventions:
%   - scalar-first quaternion q = [q0 q1 q2 q3]'
%   - Euler angles [phi theta psi] with the conversion formulas of slide 7
%     (they are NOT the 3-2-1 formulas used in the project slides)
%   - B = [0; -J^(-1)], input = wheel motor torque (slide 9 uses +J^(-1),
%     input = torque on the spacecraft: same control law, opposite sign of K)
%   - wheel motor torque is positive along the wheel spin axis;
%     the corresponding reaction torque on the spacecraft is negative.
%
% The Q and R matrices below are INITIAL Bryson-rule values. They must be
% tuned iteratively against attitude error, wheel torque and wheel momentum.
%
% Quaternion kinematics are reused exactly from Exercise 1 (no added
% stabilization term). Quaternion normalization is applied after each RK4
% step to control numerical integration drift.

clear;
clc;
close all;

%% 1. SPACECRAFT AND SIMULATION PARAMETERS

J = diag([15 19 25]);             % Spacecraft inertia [kg m^2]
J_inv = inv(J);

theta0 = deg2rad([40; -30; 20]);  % Initial Euler angles [rad]
theta_des = zeros(3,1);           % Desired Euler angles [rad]
omega0 = zeros(3,1);              % Initial body angular velocity [rad/s]

tauMax = 0.005;                   % Maximum wheel motor torque [N m]
hMax = 0.12;                      % Maximum wheel momentum [kg m^2/s]
tauAct = 0.1;                     % Wheel actuator time constant [s]

alpha = deg2rad(0);               % Pyramid angle [rad]
beta = deg2rad(30);               % Pyramid angle [rad]

dt = 0.01;                        % Fixed integration step [s]
tEnd = 1500;                      % Simulation duration [s]
t = (0:dt:tEnd)';
N = length(t);

% Course disturbance: bias + sinusoidal components with axis-dependent phase.
disturbanceBias = 1e-6;            % [N m]
disturbanceAmp = 5e-5;             % [N m]
disturbanceFreq = 1e-2;            % [rad/s]
disturbancePhase = pi*[1/4; 3/4; 1/2];

%% 2. INITIAL CONDITIONS

q0 = euler_to_quat(theta0);     % Scalar-first quaternion
assert(norm(quat_to_euler(q0) - theta0) < 1e-12, ...
    'Euler/quaternion conversion round-trip failed.');
hWheel0 = zeros(4,1);              % Wheel rotor angular momentum [kg m^2/s]
tauWheelAct0 = zeros(4,1);         % Actual wheel motor torque [N m]

% State: [quaternion(4); body rates(3); wheel torque(4); wheel momentum(4)]
x0 = [q0; omega0; tauWheelAct0; hWheel0];

%% 3. LQR DESIGN

% Linearized model from the assignment, evaluated at zero attitude and rate.
A = [zeros(3), eye(3);
     zeros(3), zeros(3)];

B = [zeros(3);
     -J_inv];

% Initial Bryson-rule weights.
% State scales: largest initial attitude angle (same on the three axes) and
% a chosen rate scale. With [40 30 20] deg, wheels 1 and 4 reach hMax.
% Input scales: approximate maximum body-axis torque available from the
% four-wheel pyramid when each wheel is limited to +/- tauMax.
angleScale = deg2rad([40; 40; 40]);
rateScale = [0.01; 0.01; 0.01];     % Initial tuning choice [rad/s]
bodyTorqueScale = [2*cos(beta)*tauMax;
                   2*cos(beta)*tauMax;
                   4*sin(beta)*tauMax];

Q = diag([1./angleScale.^2; 1./rateScale.^2]);
R = diag(1./bodyTorqueScale.^2);

% Continuous-time LQR gain.
K = lqr(A, B, Q, R);

% Basic LQR design checks.
assert(isequal(size(K), [3 6]), 'LQR gain must be 3-by-6.');
assert(all(eig(Q) > 0), 'Q must be positive definite.');
assert(all(eig(R) > 0), 'R must be positive definite.');
assert(all(real(eig(A - B*K)) < 0), ...
    'The linear closed-loop system is not asymptotically stable.');

disp('LQR gain K:');
disp(K);
disp('Closed-loop eigenvalues:');
disp(eig(A - B*K));

%% 4. FOUR-WHEEL PYRAMID GEOMETRY

% Wheel-axis matrix from the assignment geometry.
% Its alpha=0, beta=30 deg form is:
% [sqrt(3)/2   0       -sqrt(3)/2    0
%       0    sqrt(3)/2      0     -sqrt(3)/2
%      1/2     1/2         1/2       1/2]
Z = [ cos(beta)*cos(alpha), -cos(beta)*sin(alpha), ...
     -cos(beta)*cos(alpha),  cos(beta)*sin(alpha);
      cos(beta)*sin(alpha),  cos(beta)*cos(alpha), ...
     -cos(beta)*sin(alpha), -cos(beta)*cos(alpha);
      sin(beta),             sin(beta), ...
      sin(beta),             sin(beta)];

Z_pinv = pinv(Z);

assert(rank(Z) == 3, 'Wheel allocation matrix must have rank 3.');
assert(norm(Z*Z_pinv - eye(3), 'fro') < 1e-10, ...
    'Wheel allocation does not reconstruct body-axis torque.');

disp('Wheel allocation matrix Z:');
disp(Z);

%% 5. INITIALIZE LOGGING ARRAYS

X = zeros(N, length(x0));
X(1,:) = x0';

thetaLog = zeros(N,3);
omegaLog = zeros(N,3);
tauCmdLog = zeros(N,3);
tauWheelCmdLog = zeros(N,4);
tauWheelLog = zeros(N,4);
tauBodyLog = zeros(N,3);
hWheelLog = zeros(N,4);
hBodyLog = zeros(N,3);
disturbanceLog = zeros(N,3);

%% 6. FIXED-STEP RK4 INTEGRATION

% The actuator and wheel momentum states are integrated together with the
% spacecraft states. Saturation is applied inside the dynamics function.

for k = 1:N-1
    tk = t(k);
    xk = X(k,:)';

    k1 = ex3_dynamics(tk,       xk,              J, J_inv, K, Z, Z_pinv, ...
                      tauMax, hMax, tauAct, disturbanceBias, ...
                      disturbanceAmp, disturbanceFreq, disturbancePhase);
    k2 = ex3_dynamics(tk+dt/2,  xk+dt*k1/2,      J, J_inv, K, Z, Z_pinv, ...
                      tauMax, hMax, tauAct, disturbanceBias, ...
                      disturbanceAmp, disturbanceFreq, disturbancePhase);
    k3 = ex3_dynamics(tk+dt/2,  xk+dt*k2/2,      J, J_inv, K, Z, Z_pinv, ...
                      tauMax, hMax, tauAct, disturbanceBias, ...
                      disturbanceAmp, disturbanceFreq, disturbancePhase);
    k4 = ex3_dynamics(tk+dt,    xk+dt*k3,        J, J_inv, K, Z, Z_pinv, ...
                      tauMax, hMax, tauAct, disturbanceBias, ...
                      disturbanceAmp, disturbanceFreq, disturbancePhase);

    xNext = xk + dt/6*(k1 + 2*k2 + 2*k3 + k4);

    % Project quaternion and wheel momentum states onto their physical limits.
    xNext(1:4) = xNext(1:4)/norm(xNext(1:4));
    xNext(12:15) = min(max(xNext(12:15), -hMax), hMax);
    X(k+1,:) = xNext';
end

%% 7. POST-PROCESSING

for k = 1:N
    xk = X(k,:)';
    [~, out] = ex3_dynamics(t(k), xk, J, J_inv, K, Z, Z_pinv, ...
                            tauMax, hMax, tauAct, disturbanceBias, ...
                            disturbanceAmp, disturbanceFreq, disturbancePhase);

    thetaLog(k,:) = quat_to_euler(xk(1:4))';
    omegaLog(k,:) = xk(5:7)';
    tauCmdLog(k,:) = out.tauBodyCommand';
    tauWheelCmdLog(k,:) = out.tauWheelCommand';
    tauWheelLog(k,:) = out.tauWheelActual';
    tauBodyLog(k,:) = out.tauBodyActual';
    hWheelLog(k,:) = xk(12:15)';
    hBodyLog(k,:) = (Z*xk(12:15))';
    disturbanceLog(k,:) = out.disturbance';
end

quatNormError = sum(X(:,1:4).^2, 2) - 1;
wheelTorqueSaturated = abs(tauWheelLog) >= tauMax - 1e-10;
wheelMomentumSaturated = abs(hWheelLog) >= hMax - 1e-8;

%% 8. VALIDATION CHECKS AND SUMMARY

assert(max(abs(quatNormError)) < 1e-10, ...
    'Quaternion normalization error exceeds tolerance.');
assert(all(abs(tauWheelLog(:)) <= tauMax + 1e-10), ...
    'Wheel torque limit exceeded.');
assert(all(abs(hWheelLog(:)) <= hMax + 1e-8), ...
    'Wheel momentum limit exceeded.');
assert(norm(tauBodyLog + tauWheelLog*Z', 'fro') < 1e-9, ...
    'Wheel-to-body reaction torque mapping is inconsistent.');

steadyIdx = t >= (tEnd - 1000);
steadyStateErrorDeg = rad2deg(max(abs(thetaLog(steadyIdx,:)), [], 1));

fprintf('\nMaximum quaternion norm error: %.3e\n', max(abs(quatNormError)));
fprintf('Maximum absolute wheel torque: %.6f N m\n', max(abs(tauWheelLog(:))));
fprintf('Maximum absolute wheel momentum: %.6f kg m^2/s\n', ...
        max(abs(hWheelLog(:))));
fprintf('Maximum steady-state absolute attitude error (last 1000 s):\n');
fprintf('phi: %.4f deg, theta: %.4f deg, psi: %.4f deg\n', ...
        steadyStateErrorDeg(1), steadyStateErrorDeg(2), steadyStateErrorDeg(3));

fprintf('Wheel torque saturation duration per wheel [s]:\n');
disp(sum(wheelTorqueSaturated,1)*dt);
fprintf('Wheel momentum saturation duration per wheel [s]:\n');
disp(sum(wheelMomentumSaturated,1)*dt);

%% 9. PLOTS

figure('Name','Exercise 3 - Euler angles');
plot(t, rad2deg(thetaLog), 'LineWidth', 1.1);
grid on;
xlabel('Time [s]');
ylabel('Euler angles [deg]');
legend('\phi','\theta','\psi','Location','best');
title('Spacecraft attitude');

figure('Name','Exercise 3 - Angular velocity');
plot(t, omegaLog, 'LineWidth', 1.1);
grid on;
xlabel('Time [s]');
ylabel('Angular velocity [rad/s]');
legend('\omega_x','\omega_y','\omega_z','Location','best');
title('Body angular velocity');

figure('Name','Exercise 3 - Body torque');
plot(t, tauBodyLog, 'LineWidth', 1.1);
grid on;
xlabel('Time [s]');
ylabel('Body reaction torque [N m]');
legend('\tau_x','\tau_y','\tau_z','Location','best');
title('Applied body torque');

figure('Name','Exercise 3 - Wheel torque');
plot(t, tauWheelLog, 'LineWidth', 1.0);
hold on;
yline(tauMax, '--k', 'Torque limit');
yline(-tauMax, '--k');
grid on;
xlabel('Time [s]');
ylabel('Wheel motor torque [N m]');
legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4','Location','best');
title('Reaction-wheel motor torques');

figure('Name','Exercise 3 - Wheel momentum');
plot(t, hWheelLog, 'LineWidth', 1.0);
hold on;
yline(hMax, '--k', 'Momentum limit');
yline(-hMax, '--k');
grid on;
xlabel('Time [s]');
ylabel('Wheel momentum [kg m^2/s]');
legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4','Location','best');
title('Stored reaction-wheel momentum');

figure('Name','Exercise 3 - Wheel momentum in body axes');
plot(t, hBodyLog, 'LineWidth', 1.1);
grid on;
xlabel('Time [s]');
ylabel('Wheel momentum in body axes [kg m^2/s]');
legend('h_x','h_y','h_z','Location','best');
title('Reaction-wheel momentum mapped into body axes');

figure('Name','Exercise 3 - Wheel saturation');
stairs(t, double(wheelTorqueSaturated), 'LineWidth', 0.9);
grid on;
xlabel('Time [s]');
ylabel('Torque saturation (0/1)');
legend('Wheel 1','Wheel 2','Wheel 3','Wheel 4','Location','best');
title('Wheel torque saturation flags');

%% LOCAL FUNCTIONS

function [dx, out] = ex3_dynamics(t, x, J, J_inv, K, Z, Z_pinv, ...
                                  tauMax, hMax, tauAct, disturbanceBias, ...
                                  disturbanceAmp, disturbanceFreq, disturbancePhase)

    q = x(1:4);
    omega = x(5:7);
    tauWheelActuator = x(8:11);
    hWheel = x(12:15);

    % LQR state: Euler-angle error and body-rate error.
    theta = quat_to_euler(q);
    xLQR = [theta; omega];

    % LQR command: equivalent wheel-motor torque in body axes.
    % B contains -J^(-1), because wheel motor torque produces an opposite
    % reaction torque on the spacecraft.
    tauBodyCommand = -K*xLQR;
    tauWheelCommand = Z_pinv*tauBodyCommand;

    % First-order actuator; wheel motor torque is physically saturated.
    tauWheelActuatorDot = (tauWheelCommand - tauWheelActuator)/tauAct;
    tauWheelActual = min(max(tauWheelActuator, -tauMax), tauMax);

    % Stop momentum accumulation at the wheel momentum limits.
    atPositiveLimit = (hWheel >= hMax) & (tauWheelActual > 0);
    atNegativeLimit = (hWheel <= -hMax) & (tauWheelActual < 0);
    blocked = atPositiveLimit | atNegativeLimit;
    tauWheelActual(blocked) = 0;

    % Wheel rotor momentum in body coordinates.
    hBody = Z*hWheel;

    % Reaction torque on the spacecraft is opposite to wheel motor torque.
    tauBodyActual = -Z*tauWheelActual;

    disturbance = disturbanceBias*ones(3,1) + ...
        disturbanceAmp*sin(disturbanceFreq*t + disturbancePhase);

    omegaDot = J_inv*(disturbance + tauBodyActual - ...
                      cross(omega, J*omega + hBody));
    qDot = quat_kinematics_course(q, omega);
    hWheelDot = tauWheelActual;

    dx = [qDot; omegaDot; tauWheelActuatorDot; hWheelDot];

    if nargout > 1
        out.tauBodyCommand = tauBodyCommand;
        out.tauWheelCommand = tauWheelCommand;
        out.tauWheelActual = tauWheelActual;
        out.tauBodyActual = tauBodyActual;
        out.disturbance = disturbance;
    end
end

function q = euler_to_quat(theta)
    phi = theta(1);
    th  = theta(2);
    psi = theta(3);

    c1 = cos(phi/2); s1 = sin(phi/2);
    c2 = cos(th/2);  s2 = sin(th/2);
    c3 = cos(psi/2); s3 = sin(psi/2);

    q = [c1*c2*c3 - s1*s2*s3;
         s1*c2*c3 + c1*s2*s3;
         c1*s2*c3 - s1*c2*s3;
         c1*c2*s3 + s1*s2*c3];
    q = q/norm(q);
end

function theta = quat_to_euler(q)
    q = q/norm(q);
    q0 = q(1); q1 = q(2); q2 = q(3); q3 = q(4);

    phi = atan2(2*(q0*q1 - q2*q3), ...
                q0^2 - q1^2 - q2^2 + q3^2);
    sTheta = 2*(q0*q2 + q1*q3);
    sTheta = min(max(sTheta, -1), 1);
    theta = asin(sTheta);
    psi = atan2(2*(q0*q3 - q1*q2), ...
                q0^2 + q1^2 - q2^2 - q3^2);

    theta = [phi; theta; psi];
end

function qDot = quat_kinematics_course(q, omega)
    % Same scalar-first quaternion kinematics as Exercise 1.
    q0 = q(1);
    qv = q(2:4);

    q0Dot = -0.5*dot(omega,qv);
    qvDot =  0.5*(q0*omega-cross(omega,qv));

    qDot = [q0Dot; qvDot];
end

