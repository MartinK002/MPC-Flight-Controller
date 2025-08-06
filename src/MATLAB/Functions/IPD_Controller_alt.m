function [output, debug] = IPD_Controller_alt(phi_des, u, z_desired, x0, V)
%IPD_CONTROLLER Summary of this function goes here
%   Detailed explanation goes here

% loops: angles -> rates -> control deflections
% loop structure: -I-PD on only important outputs to ensure correct tracking
%                  with minimal SS error
%                 - PD on everything below

global integral_T integral_z integral_phi_err theta_start dT_start Td
global q_err_prev p_err_prev theta_err_prev phi_prev u_prev z_prev

%% Max values
theta_max = deg2rad(30);
q_max = deg2rad(100);
p_max = deg2rad(100);

dl_max = deg2rad(30);
dm_max = deg2rad(30);
dn_max = deg2rad(30);

%% Inputs
P = x0(1:3);
v = norm(V, 2);
u_real = x0(4);
z = P(3);

p = x0(7);
q = x0(8);
r = x0(9);

phi = x0(10);
theta = x0(11);

%% TECS reference setting
z_error = -(z_desired - z);
u_error = u - u_real;

%% altitude and speed control via TECS
% We wanna remove steady state error and want the reference transition to
% be smooth hence I-PD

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

%% Rate setting + L1 reference handling
% We want L1 reference to be exact with no steady state error hence I-PD,
% for rates we don't care about steady state error as long as upper loop
% (the true outputs) are satisfied

% Gains
Kp_phi = 0.1; Ki_phi = 0.1; Kd_phi = 0;
Kp_theta = 5; Kd_theta = 0;

% Errors
phi_err = phi_des - phi;
theta_err = theta_des - theta;

% I-PD handling of phi
p_des = Kp_phi * phi_err + Ki_phi * integral_phi_err - Kd_phi * (phi-phi_prev)/Td;
phi_prev = phi;
p_des = max(-p_max, min(p_des, p_max));
% anti-windup intervention
if abs(p_des) < p_max
    integral_phi_err = integral_phi_err + Td * phi_err;
end


% PD handling of theta tracking (not an output we care about, just a carrot
% on a stick)
q_des = Kp_theta * theta_err + Kd_theta * (theta_err - theta_err_prev)/Td;
theta_err_prev = theta_err;
q_des = max(-q_max, min(q_des, q_max));

% stabilizing yaw motion
r_des = 0;


%% Control surface setting
% One more PD loop, we don't care about stationary error with these lower
% loops

% Gains
Kp_p = 0.5; Kd_p = 0;
Kp_q = 1; Kd_q = 0.01;
Kp_r = 0;

% Errors
p_err = (p_des - p);
q_err = -(q_des - q);
r_err = -(r_des - r);

% PD handling of rate error to generate control command
dl_cmd = Kp_p * p_err + Kd_p * (p_err - p_err_prev)/Td;
p_err_prev = p_err;
dl_cmd = max(-dl_max, min(dl_cmd, dl_max));

dm_cmd = Kp_q * q_err + Kd_q * (q_err - q_err_prev)/Td;
q_err_prev = q_err;
dm_cmd = max(-dm_max, min(dm_cmd, dm_max));

dn_cmd = max(-dn_max, min(Kp_r * r_err, dn_max));

% Exporting command as function output
output = [dl_cmd; dm_cmd; dn_cmd; dT_cmd];

debug = [u; z_desired; theta_des; phi_des; p_des; q_des; r_des];

end

