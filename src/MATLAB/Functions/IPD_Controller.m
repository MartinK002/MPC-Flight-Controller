function [u, debug] = IPD_Controller(phi_des, e_total_rate_des, e_diff_rate_des, x0, V)
%IPD_CONTROLLER Summary of this function goes here
%   Detailed explanation goes here

% loops: angles -> rates -> control deflections
% loop structure: -I-PD on only important outputs to ensure correct tracking
%                  with minimal SS error
%                 - PD on everything below

global integral_T integral_e_diff integral_phi_err theta_start dT_start Td
global q_err_prev p_err_prev theta_err_prev e_total_prev e_diff_prev phi_prev v_prev
global g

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

p = x0(7);
q = x0(8);
r = x0(9);

phi = x0(10);
theta = x0(11);

%% TECS reference setting
% real energies
sin_gamma = V(3)/v;
v_dot = (v - v_prev) / Td;
v_prev = v;

e_total_rate = v_dot/g + sin_gamma;
e_diff_rate = sin_gamma - v_dot/g;

% energy errors
e_total_error = e_total_rate_des - e_total_rate;
e_diff_error = e_diff_rate_des - e_diff_rate;

%% altitude and speed control via TECS
% We wanna remove steady state error and want the reference transition to
% be smooth hence I-PD

Kp_T = 1; Ki_T = 1; Kd_T = 0;
Kp_diff = 2; Ki_diff = 1; Kd_diff = 0;

dT_cmd = -Kp_T * e_total_rate + Ki_T * integral_T + dT_start - Kd_T * (e_total_rate - e_total_prev)/Td;
e_total_prev = e_total_rate;
dT_cmd = max(0.1, min(dT_cmd, 1));
if ((dT_cmd < 1)  && (dT_cmd > 0.1))
    integral_T = integral_T + Td * e_total_error;
end


theta_des = -Kp_diff * e_diff_rate + Ki_diff * integral_e_diff + theta_start - Kd_diff * (e_diff_rate - e_diff_prev)/Td;
e_diff_prev = e_diff_rate;
theta_des = max(-theta_max, min(theta_des, theta_max));
if abs(theta_des) < theta_max
    integral_e_diff = integral_e_diff + Td * e_diff_error;
end

%% Rate setting + L1 reference handling
% We want L1 reference to be exact with no steady state error hence I-PD,
% for rates we don't care about steady state error as long as upper loop
% (the true outputs) are satisfied

% Gains
Kp_phi = 0.01; Ki_phi = 1; Kd_phi = 0;
Kp_theta = 1; Kd_theta = 0;

% Errors
phi_err = phi_des - phi;
theta_err = theta_des - theta;

% I-PD handling of phi
p_des = -Kp_phi * phi + Ki_phi * integral_phi_err - Kd_phi * (phi-phi_prev)/Td;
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
Kp_p = 0.01; Kd_p = 0;
Kp_q = 1; Kd_q = 0;
Kp_r = 0;

% Errors
p_err = -(p_des - p);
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
u = [dl_cmd; dm_cmd; dn_cmd; dT_cmd];
debug = [e_total_rate; e_diff_rate; theta_des; phi_des; p_des; q_des; r_des];

end

