function xdot = IESEKF_prop_model(x, IMUMeasurements)
%ESEKF_PROP_MODEL(x, IMUMeasurements) is the dynamic model for EKF
%propagation
%   This function returns the state derivatives of the full position,
%   velocity, orientation, bias and wind estimation EKF
% This is the same as for non-error state EKF

% EKF Variables: * p_n,p_e,p_d - NED position
%                * v_n, v_e, v_d - NED velocity vector
%                * b_ax, b_ay, b_az - accelerometer biases
%                * b_gx, b_gy, b_gz - gyroscope biases
%                * q0, q1, q2, q3 - attitude quaternion
%                * w_N, w_E - planar wind vector

%% Unpacking states
f = IMUMeasurements(1:3);
omega = IMUMeasurements(4:end);

p_n = x(1);
p_e = x(2);
p_d = x(3);
v_n = x(4);
v_e = x(5);
v_d = x(6);
b_ax = x(7);
b_ay = x(8);
b_az = x(9);
b_gx = x(10);
b_gy = x(11);
b_gz = x(12);
q0 = x(13);
q1 = x(14);
q2 = x(15);
q3 = x(16);
w_n = x(17);
w_e = x(18);

g = [0; 0; 9.81]; % grav acceleration vector in NED

%% Packing states into vectors as needed
p = [p_n; p_e; p_d];
v = [v_n; v_e; v_d];
b_a = [b_ax; b_ay; b_az];
b_g = [b_gx; b_gy; b_gz];
q = [q0; q1; q2; q3];
w = [w_n; w_e; 0];

%% Matrices
Omega = @(omx, omy, omz) [0 -omx -omy -omz; omx  0  omz -omy; omy -omz  0  omx; omz  omy -omx  0];

%% Navigation equation
p_dot = v;

%% Translation equations
f_corr = f - b_a;
%v_rot_quat = quatmultiply(quatmultiply(q', [0; f_corr]'), quatinv(q'));
v_rot_quat = quat_rotate(q, f_corr);
v_dot = v_rot_quat + g;

%% Rotation equations
omega_corr = omega - b_g;
q_dot = 0.5 * Omega(omega_corr(1), omega_corr(2), omega_corr(3)) * q;

%% Accelerometer and gyroscope random walk
b_adot = zeros(3, 1); % + std_dev_badot .* randn(3,1);
b_gdot = zeros(3, 1); % + std_dev_bgdot .* randn(3,1);

%% Wind random walk
w_dot = zeros(2,1); % + [std_dev_wdot .* randn(2,1); 0];

%% Packing everything into output vector
xdot = [p_dot; v_dot; b_adot; b_gdot; q_dot; w_dot];

end

