clc
clear all
close all

load("testvarsforF.mat");

%% get states in new format, assume bias of mag and baro are zero
x_hat_test = zeros(20,1);
x_hat_test(1:6) = x_hat0_test(1:6);
x_hat_test(7:10) = x_hat0_test(13:16);
x_hat_test(11:16) = x_hat0_test(7:12);

dt = 1/100;
F = F_func(x_hat_test, IMUMeasurements_test, dt);

Fn = F(1:9, 1:9);
Fb = F(1:9, 10:19);

P_test = randn(19);
P_test = P_test*P_test';


Pnn = P_test(1:9, 1:9);
Pnb = P_test(1:9, 10:end);
Pbb = P_test(10:end, 10:end);

Fn*Pnn*Fn'