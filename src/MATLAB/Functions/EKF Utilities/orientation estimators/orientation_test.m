clc
clear all
close all
load('EKF_data.mat');

% Unpack orientation data
phi = X_out(10,1:i);   % roll
theta = X_out(11,1:i); % pitch
psi = wrapToPi(X_out(12,1:i));   % yaw (heading)




% Mahoney test
[q_mah, b_gmah] = mahony_filter(f, omega, q_mahprev, b_gmahprev, T_mag);
q_mah_out(i) = q_mah;
b_gmah_out(i) = b_gmah;