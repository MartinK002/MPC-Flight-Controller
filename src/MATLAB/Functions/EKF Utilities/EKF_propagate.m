function [x_hat, P_new] = EKF_propagate(x_hat0, IMUMeasurements, P, Q, dt)
%EKF_PROPAGATE Summary of this function goes here
%   Detailed explanation goes here

% Get jacobian of propagation dynamics model
F = eye(18) + f_propJacobian(x_hat0', IMUMeasurements')*dt;


% Propagate one step via RK4
x_hat = RK4_step(@EKF_prop_model, x_hat0, IMUMeasurements, dt);

% Re-normalize quaternion
q = x_hat(13:16);
q = q/norm(q);
x_hat(13:16) = q;

% Propagate covariance matrix
P_new = F * P * F' + Q;

end

