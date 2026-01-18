function [x_hat, P_new] = ESEKF_innovate_aug(x_hat0, meas_cell, P, R_cell, meas_enums)
%ESEKF_INNOVATE(x_hat0, realMeasurement, P, R, sensorEnumerator) performs
%               innovation update of system states
%   Perform correction based on measurements using error states
%   \delta x = [\delta p (1:3) \delta v(4:6) \delta b_a(7:9) \delta b_g(10:12) \delta theta (13:15) \delta w (16:17)]'
%   x_hat0 = [p(1:3) v(4:6) b_a(7:9) b_g(10:12) q(13:16) w(17:18)]'


%% Unpack all measurements at k-th time step
temp_measurements = cell(length(meas_enums), 1);
temp_jacobians = cell(length(meas_enums), 1);
for i=1:length(meas_enums)
    % Get modelled measurement for current sensor reading
    temp_measurements{i} = EKF_measurement_model(x_hat0, meas_enums{i});

    % Get Jacobian of measurement model
    temp_jacobians{i} = ESEKF_meas_jacobian(x_hat0, meas_enums{i}); % get error-state jacobian n x 17

end

%% Vertically concatenate measurements, model measurements, jacobians and covariancaes
realMeasurements = vertcat(meas_cell{:});
modelMeasurements = vertcat(temp_measurements{:});
H = vertcat(temp_jacobians{:});
R = blkdiag(R_cell{:});

%% Get residual of measurement
residual = realMeasurements - modelMeasurements; % get residual

%% Get innovation covariance
S = H * P * H' + R;

%% Get Kalman gain
K = P * H' / S;

%% Get innovation contribution
r = K * residual;

% Update additive states
x_hat = zeros(size(x_hat0));
x_hat(1:12) = x_hat0(1:12) + r(1:12);       % update from position to biases normally
x_hat(17:18) = x_hat0(17:18) + r(16:17); % update wind normally

% Update quaternion using group operations
q_old = x_hat0(13:16);
q_innovation = [1; 0.5*r(13:15)];
q_new = quatmultiply(q_old', q_innovation')';
q_new = q_new / norm(q_new);
x_hat(13:16) = q_new;

% Get innovated covariance
I = eye(size(P));
P_new = (I - K * H) * P * (I - K * H)' + K * R * K'; % using Joseph form for numerical stability

end

