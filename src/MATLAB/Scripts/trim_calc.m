clc
clear

% This script calculates the steady state, level flight trim inputs and
% conditions. The calculation is done by minimizing the cost function
% trim_cost.m using fmincon

d2r = pi/180;
% Initial guess: [u, w, theta, dm, dT]
x0 = [15; 0; deg2rad(5); deg2rad(0); 0.5];

% Bounds: [u; w; theta; dm; dT]
lb = [5;  -5; deg2rad(-10); deg2rad(-15); 0.1];
ub = [40;  5; deg2rad(15);  deg2rad(15);  1.0];

options = optimoptions('fmincon','Display','iter','Algorithm','sqp');
[xu_trim, fval] = fmincon(@trim_cost, x0, [], [], [], [], lb, ub, [], options);
xu_trim'

