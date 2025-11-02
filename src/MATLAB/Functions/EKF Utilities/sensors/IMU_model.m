function [f, omega_out] = IMU_model(x, xdot, b_a, b_g, Ts)
%IMU_MODEL(x, xdot, b_a, b_g), returns accel and gyro reading
%   Calculates simulated ICM20948 accel and gyro reading based on empirical
%   experiments

% Gravitational acceleration
g = [0; 0; 9.81];

% Unpacking states and derivatives
omega = x(7:9);     % body rates
v = x(4:6);         % body velocities
phi = x(10);
theta = x(11);
psi = x(12);
vdot = xdot(4:6);

% Rotating grav to body frame
R_NED2b = rotmat_NED_2_body(phi, theta, psi);
g_b = R_NED2b * g;

% Generating noise
%stddev_accel = sqrt(Ts)*sqrt([0.0048; 0.0044; 0.0045]);
stddev_accel = sqrt(Ts)*sqrt([0.2379; 0.2219; 0.2240]);
noise_accel = stddev_accel .* randn(3,1); % noise scaled by sample time interval

%stddev_gyro = sqrt(Ts)*sqrt([0.0006; 0.0007; 0.0011]);
stddev_gyro = sqrt(Ts)*sqrt([0.0299; 0.0354; 0.0545]);
noise_gyro = stddev_gyro .* randn(3,1);   % noise scaled by sample time interval

% Calculating IMU reading
omega_out = omega + b_g + noise_gyro;
f = vdot + cross(omega, v) - g_b + b_a + noise_accel;
end

