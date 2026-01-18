function [x_hat, P_new] = IESEKF_propagate(x_hat0, IMUMeasurements, P, Q, dt)
%EKF_PROPAGATE Summary of this function goes here
%   Detailed explanation goes here

% Get jacobian of propagation dynamics model
n = length(x_hat0) - 1;
F = eye(n) + f_IESEKFpropJacobian(x_hat0, IMUMeasurements)*dt; % ZOH discretization

% Propagate one step via RK4
x_hat = RK4_step(@EKF_prop_model, x_hat0, IMUMeasurements, dt);

% Re-normalize quaternion
q = x_hat(13:16);
q = q/norm(q);
x_hat(13:16) = q;

% Propagate covariance matrix
P_new = F * P * F' + Q;

end

