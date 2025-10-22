syms q0 q1 q2 q3
syms b_gx b_gy b_gz
syms b_ax b_ay b_az
syms omegax omegay omegaz
q = [q0; q1; q2; q3];
b_g = [b_gx; b_gy; b_gz];
b_a = [b_ax; b_ay; b_az];

states = [q; b_g; b_a;];
omega_meas = [omegax; omegay; omegaz];

%% State jacobian
Omega = @(omx, omy, omz) [0 -omx -omy -omz; omx  0  omz -omy; omy -omz  0  omx; omz  omy -omx  0];

%% Bias dynamics
b_gdot = zeros(3,1);
b_adot = zeros(3,1);

%% Orientation dynamics
omega_corr = omega_meas - b_g;
q_dot = 0.5 * Omega(omega_corr(1), omega_corr(2), omega_corr(3)) * q;

%% Outputs
xdot = [q_dot; b_gdot; b_adot];

f_propOrientation = jacobian(xdot, states);
f_propOrientationJacobian = matlabFunction(f_propOrientation, 'File', 'f_propJacobian', 'Vars', {states.', omega_meas.'}, 'Optimize', true);


%% Measurement jacobian

% magnetometer
I = 62.5833 * pi/180; % mag inclination
D = 4.9167 * pi/180; % mag declination
mag = 55e-6 * [cos(I)*cos(D);cos(I)*sin(D);sin(I)];
z_mag = quat_rotate([q(1); -q(2:end)], mag); % inverse quaternion to rotate from NED to body

h_mag = jacobian(z_mag, states)
h_magJacobian = matlabFunction(h_mag, 'File', 'h_magJacobian', 'Vars', {states.'}, 'Optimize', true);

% accelerometer

vdot =

f = vdot + cross(omega, v) - g_b + b_a + noise_accel;