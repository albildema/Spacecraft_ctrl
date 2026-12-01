clear
close all
clc

wb0 = [0; 0.1; 0.2];
q0 = [0.5; 0.5; 0.5; 0.5];
Ix = 10;
Iy = 15;
Iz = 20;
I = diag([Ix; Iy; Iz]);
M = [0; 0; 0];

Tfin = 60;
dt = 0.01;

k = 1;

%simulink

out = sim('sdc1_model.slx');

w = out.w;


figure
plot(w.time, squeeze(w.data)')
grid on


q = out.q;

figure
plot(q.time, squeeze(q.data)')
grid on

err = out.err;

figure
plot(err.time, squeeze(err.data)')


h = out.h;

figure
plot(h.time, squeeze(h.data)')

hmod = out.hmod;

figure
plot(hmod.time, squeeze(hmod.data)')

T = out.T;

figure
plot(T.time, squeeze(T.data)')


hI = out.hI;

figure
plot(hI.time, squeeze(hI.data)')



