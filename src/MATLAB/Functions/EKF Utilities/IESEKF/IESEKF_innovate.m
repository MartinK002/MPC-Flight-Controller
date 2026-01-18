function [x_hat, P_new] = IESEKF_innovate(x_hat0, realMeasurement, P, R, sensorEnumerator)
%ESEKF_INNOVATE(x_hat0, realMeasurement, P, R, sensorEnumerator) performs
%               innovation update of system states
%   Perform correction based on measurements using error states
%   \delta x = [\delta p (1:3) \delta v(4:6) \delta b_a(7:9) \delta b_g(10:12) \delta theta (13:15) \delta w (16:17)]' 
%   x_hat0 = [p(1:3) v(4:6) b_a(7:9) b_g(10:12) q(13:16) w(17:18)]'

%% Get modelled measurement for current sensor reading
modelMeasurement = EKF_measurement_model(x_hat0, sensorEnumerator);

%% Get Jacobian of measurement model
H = IESEKF_meas_jacobian(x_hat0, sensorEnumerator); % get error-state jacobian n x 17

%% Get residual of measurement
residual = realMeasurement - modelMeasurement; % get residual from nominal states

%% Get innovation covariance
S = H * P * H' + R;

%% Get Kalman gain
K = P * H' / S;

%% Get innovation contribution
r = K * residual;

%% Update states
R_b2NED = quat2rotm(x_hat0(13:16)');
x_hat = zeros(size(x_hat0));

% Update pos and vel by transforming body error state to NED
x_hat(1:3) = x_hat0(1:3) + R_b2NED * r(1:3);
x_hat(4:6) = x_hat0(4:6) + R_b2NED * r(4:6);

% Update b_a and b_g
x_hat(7:12) = x_hat0(7:12) + r(7:12);

% Update wind (already in NED)
x_hat(17:end) = x_hat0(17:18) + r(16:17); 

% Update quaternion using group operations
q_old = x_hat0(13:16);
q_innovation = [1; 0.5*r(13:15)];
q_new = quatmultiply(q_innovation', q_old')';
q_new = q_new / norm(q_new);
x_hat(13:16) = q_new;

% Get innovated states
I = eye(size(P));
P_new = (I - K * H) * P * (I - K * H)' + K * R * K'; % using Joseph form for numerical stability

end

