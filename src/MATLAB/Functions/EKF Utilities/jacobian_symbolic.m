%% Run to recalculate analytic jacobian functions

syms p_n p_e p_d
syms v_n v_e v_d
syms b_ax b_ay b_az
syms b_gx b_gy b_gz
syms w_n w_e
syms q0 q1 q2 q3

% EKF Variables: * p_n,p_e,p_d - NED position
%                * v_n, v_e, v_d - NED velocity vector
%                * b_ax, b_ay, b_az - accelerometer biases
%                * b_gx, b_gy, b_gz - gyroscope biases
%                * q0, q1, q2, q3 - attitude quaternion
%                * w_N, w_E - planar wind vector

% NOTE: q will be built as a rotation from body to NED!

states = [p_n p_e p_d v_n v_e v_d b_ax b_ay b_az b_gx b_gy b_gz q0 q1 q2 q3 w_n w_e].';
%% Measurement jacobian

% GPS
p = [p_n; p_e; p_d];
z_pos = p;

v = [v_n; v_e; v_d];
z_vel = v;

z_gps = [z_pos; z_vel];
h_gps = jacobian(z_gps, states)
h_gpsJacobian = matlabFunction(h_gps, 'File', 'h_gpsJacobian', 'Vars', {states.'}, 'Optimize', true);

% barometer
%syms const1 const2 p_0
const1 = 2.2558e-05; % L/T0;
const2 = 5.2559; % g/(R*L)
p_0 = 1e5;

h = -p_d;
%z_baro = p_0 * (1 - const1 * h)^const2;
z_baro = p_0*(const1*p_d + 1)^const2;
h_baro = jacobian(z_baro, states)
h_baroJacobian = matlabFunction(h_baro, 'File', 'h_baroJacobian', 'Vars', {states.'}, 'Optimize', true);

% pitot
%syms rho
rho = 1.225;
v = [v_n; v_e; v_d];
w = [w_n; w_e; 0];
q = [q0; q1; q2; q3];
v_ned = v - w;
v_body = quat_rotate([q(1); -q(2:end)], v_ned); % inverse quaternion to rotate from NED to body
z_pitot = 0.5*rho*(v_body)'*v_body;

h_pitot = jacobian(z_pitot, states)
h_pitotJacobian = matlabFunction(h_pitot, 'File', 'h_pitotJacobian', 'Vars', {states.'}, 'Optimize', true);

% magnetometer
I = 62.5833 * pi/180; % mag inclination
D = 4.9167 * pi/180; % mag declination
mag = 55e-6 * [cos(I)*cos(D);cos(I)*sin(D);sin(I)];
mag = mag/norm(mag);
z_mag = quat_rotate([q(1); -q(2:end)], mag); % inverse quaternion to rotate from NED to body

h_mag = jacobian(z_mag, states)
h_magJacobian = matlabFunction(h_mag, 'File', 'h_magJacobian', 'Vars', {states.'}, 'Optimize', true);


%% System dynamics jacobian
syms f_x f_y f_z omega_x omega_y omega_z
f = [f_x; f_y; f_z];
omega = [omega_x; omega_y; omega_z];
IMUMeasurements = [f;omega];

g = [0; 0; 9.80645]; % grav acceleration vector in NED

%% Noise variances
% std_dev_accel = [0.0690; 0.0666; 0.0669];
% std_dev_gyro = [0.0245    0.0266    0.0330];

std_dev_badot = [6.9260e-04; 6.6903e-04; 6.7290e-04];
std_dev_bgdot = [2.6952e-04; 2.9545e-04; 3.5468e-04];

std_dev_wdot = [1; 1]; % placeholder
%% Random variables
% noise_a = std_dev_accel .* randn(3,1);
% noise_g = std_dev_gyro .* randn(3,1);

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
f_corr = (f - b_a);
v_rot_quat = quat_rotate(q, f_corr);
v_dot = v_rot_quat + g;

%% Rotation equations
omega_corr = omega - b_g;
q_dot = 0.5 * Omega(omega_corr(1), omega_corr(2), omega_corr(3)) * q;

%% Accelerometer and gyroscope random walk
b_adot = std_dev_badot .* randn(3,1);
b_gdot = std_dev_bgdot .* randn(3,1);

%% Wind random walk
w_dot = [std_dev_wdot .* randn(2,1)];

%% Packing everything into output vector
xdot = [p_dot; v_dot; b_adot; b_gdot; q_dot; w_dot];

f_prop =  jacobian(xdot, states)
f_propJacobian = matlabFunction(f_prop, 'File', 'f_propJacobian', 'Vars', {states.', IMUMeasurements.'}, 'Optimize', true);