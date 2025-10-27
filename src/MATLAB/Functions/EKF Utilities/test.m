

eps = 1e-5; % more reasonable
n = length(x_hat(:,12960));
jacob = zeros(3, n);

x0 = x_hat(:,12960);

for i = 1:n
    dx = zeros(n,1);
    dx(i) = eps;

    x_plus = x0 + dx;
    x_minus = x0 - dx;

    % if this is a quaternion element, renormalize
    x_plus(13:16) = x_plus(13:16) / norm(x_plus(13:16));
    x_minus(13:16) = x_minus(13:16) / norm(x_minus(13:16));

    f_plus = EKF_measurement_model(x_plus, EKFSensorCall.MAGNETOMETER);
    f_minus = EKF_measurement_model(x_minus, EKFSensorCall.MAGNETOMETER);

    jacob(:, i) = (f_plus - f_minus) / (2 * eps);
end

h_magJacobian(x_hat(:,12960)')' 
jacob'