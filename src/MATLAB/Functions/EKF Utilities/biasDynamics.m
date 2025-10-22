function [b_a, b_g] = biasDynamics(x, dt)
%BIASDYNAMICS Summary of this function goes here
%   Detailed explanation goes here
b_aprev = x(1:3);
b_gprev = x(4:6);

stddev_bias_accel = [6.9260e-04; 6.6903e-04; 6.7290e-04]; % continuous stddev of accel bias
stddev_bias_gyro = [2.6952e-04; 2.9545e-04; 3.5468e-04]; % continuous stddev of gyro bias

b_a = b_aprev + stddev_bias_accel .* sqrt(dt) .* randn(3,1);
b_g = b_gprev + stddev_bias_gyro .* sqrt(dt) .* randn(3,1);
end

