function [output, debug] = EKF_Cascade_Controller(phi_des, u, z_desired, x_hat, omega)
%Cascade_Controller(phi_des, u, z_desired, x0, V) function which
%   computes reference values of flight variables such as angles, rates and
%   control deflections
% Inputs are desired roll, forward velocity and altitude (from L1), current
% state vector and current NED velocity vector.
%
% The controller is made of several loops in a cascade:
%   1.  - Velocity control via PI-D (doesn't feed into anything else)
%       - Altitude control via PI-D : generates pitch angle SP
%   2.  - Roll, pitch setpoint converted into respective angular rate SP
%         via P control
%       - Yaw rate setpoint generated from roll and pitch using coordinated
%         turn "algorithm"
%       - Euler angle rates are converted to body axis rates (p,q,r) via
%         Jacobian
%   3.  - Body axis rates are converted into aileron, elevator and rudder
%         control signal via PI
%
% All outputs are saturated and anti-windup measures are taken where
% applicable.

global theta_start dT_start Td
global u_prev z_prev

g = 9.81;

%% Handling persistent variables
persistent integral_T integral_z integral_phi_err integral_p_err integral_q_err integral_r_err
if isempty(integral_T)
    integral_T = 0;
end
if isempty(integral_z)
    integral_z = 0;
end
if isempty(integral_phi_err)
    integral_phi_err = 0;
end
if isempty(integral_p_err)
    integral_p_err = 0;
end
if isempty(integral_q_err)
    integral_q_err = 0;
end
if isempty(integral_r_err)
    integral_r_err = 0;
end

%% Max values
theta_max = deg2rad(45);

dl_max = deg2rad(30);
dm_max = deg2rad(30);
dn_max = deg2rad(30);

%% Inputs
P = x_hat(1:3);
v_vect = x_hat(4:6);
v = norm(v_vect, 2);
u_real = v;
z = P(3);

p = omega(1);
q = omega(2);
r = omega(3);

quat = x_hat(13:16);
angles = quat2eul(quat');
psi = angles(1);
theta = angles(2);
phi = angles(3);


%% Altitude and velocity error calculation
z_error = -(z_desired - z);
u_error = u - u_real;

%% Altitude and speed control
% We wanna remove steady state error and want the reference transition to
% be smooth hence PI-D

Kp_T = 0.5; Ki_T = 0.2; Kd_T = 0;
Kp_diff = 0.3; Ki_diff = 0.1; Kd_diff = 0.01;

dT_cmd = Kp_T * u_error + Ki_T * integral_T + dT_start - Kd_T * (u_real - u_prev)/Td;
u_prev = u_real;
dT_cmd = max(0.1, min(dT_cmd, 1));
if ((dT_cmd < 1)  && (dT_cmd > 0.1))
    integral_T = integral_T + Td * u_error;
end


theta_des = Kp_diff * z_error + Ki_diff * integral_z + theta_start - Kd_diff * (z - z_prev)/Td;
z_prev = z;
theta_des = max(-theta_max, min(theta_des, theta_max));
if abs(theta_des) < theta_max
    integral_z = integral_z + Td * z_error;
end

%% Rate setting (euler angle rates)
% Useing angle loop and coordinated turn algorithm to generate euler angle
% rates

Kp_thetadot = 9;
Kp_phidot = 8;

theta_err = theta_des - theta;
phi_err = phi_des - phi;

% Euler angle rates
thetadot_des = Kp_thetadot * theta_err;
phidot_des = Kp_phidot * phi_err;
psidot_des = g / v * tan(phi_des) * cos(theta_des);

eulerRateVec = [phidot_des; thetadot_des; psidot_des];
Jacobian_NED2b = [1     0            -sin(theta_des);
    0 cos(phi_des) sin(phi_des)*cos(theta_des);
    0 -sin(phi_des) cos(phi_des)*cos(theta_des)];

omega_b_des = Jacobian_NED2b * eulerRateVec;

% Unpacking rates
p_des = omega_b_des(1);
q_des = omega_b_des(2);
r_des = omega_b_des(3);


%% Control surface setting
% One more PD loop, we don't care about stationary error with these lower
% loops

% Gains
Kp_p = 0.3; Ki_p = 0.1;
Kp_q = 0.3; Ki_q = 0.8;
Kp_r = 1.5; Ki_r = 1;

% Errors
p_err = (p_des - p);
q_err = -(q_des - q);
r_err = -(r_des - r);

% PI handling of rate error to generate control command
dl_cmd = Kp_p * p_err + Ki_p * integral_p_err;
dl_cmd = max(-dl_max, min(dl_cmd, dl_max));
if(abs(dl_cmd) < dl_max)
    integral_p_err = integral_p_err + p_err * Td;
end

dm_cmd = Kp_q * q_err + Ki_q * integral_q_err;
dm_cmd = max(-dm_max, min(dm_cmd, dm_max));
if(abs(dm_cmd) < dm_max)
    integral_q_err = integral_q_err + q_err * Td;
end

dn_cmd = Kp_r * r_err + Ki_r * integral_r_err;
dn_cmd = max(-dn_max, min(dn_cmd, dn_max));
if(abs(dn_cmd) < dn_max)
    integral_r_err = integral_r_err + r_err * Td;
end

% Exporting command as function output
output = [dl_cmd; dm_cmd; dn_cmd; dT_cmd];

debug = [u; z_desired; theta_des; phi_des; p_des; q_des; r_des];

end

