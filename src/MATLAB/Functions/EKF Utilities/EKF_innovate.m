function [x_hat, P_new] = EKF_innovate(x_hat0, realMeasurement, P, R, sensorEnumerator)
%EKF_INNOVATE Summary of this function goes here
%   Detailed explanation goes here

% Get modelled measurement for current sensor reading
modelMeasurement = EKF_measurement_model(x_hat0, sensorEnumerator);

% Get Jacobian of measurement model
H = EKF_meas_jacobian(x_hat0, sensorEnumerator);

% Get residual of measurement
residual = realMeasurement - modelMeasurement;
% Get innovation covariance
S = H * P * H' + R;

% Get Kalman gain
K = P * H' * S^-1;

% Get innovated states
I = eye(18);
x_hat = x_hat0 + K * residual;
P_new = (I - K * H) * P * (I - K * H)' + K * R * K'; % using Joseph form for numerical stability

% Normalize quaternion
q = x_hat(13:16);
q = q/norm(q);
x_hat(13:16) = q;

end

