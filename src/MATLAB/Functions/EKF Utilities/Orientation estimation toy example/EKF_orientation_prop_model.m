function xdot = EKF_orientation_prop_model(x, IMUMeasurements)
%EKF_ORIENTATION_PROP_MODEL Summary of this function goes here
%   Detailed explanation goes here
% x = [q0 q1 q2 q3 b_g' b_a'];

%% Unpacking states and inputs
q = x(1:4);
b_g = x(5:7);
b_a = x(8:end);

omega_meas = IMUMeasurements;

Omega = @(omx, omy, omz) [0 -omx -omy -omz; omx  0  omz -omy; omy -omz  0  omx; omz  omy -omx  0];

%% Bias dynamics
b_gdot = zeros(3,1);
b_adot = zeros(3,1);

%% Orientation dynamics
omega_corr = omega_meas - b_g;
q_dot = 0.5 * Omega(omega_corr(1), omega_corr(2), omega_corr(3)) * q;

%% Outputs
xdot = [q_dot; b_gdot; b_adot];

end