function [u_cmd, rate_debug] = PID_Controller(x0, p_ref)
%PID_CONTROLLER Summary of this function goes here
%   Detailed explanation goes here

%% Misc crap

% controls which need trim intervention
dT_trim = 0.3388;

% Max rates
p_max = deg2rad(10);
q_max = deg2rad(30);
r_max = deg2rad(30);

% Max control deflections
dl_max = 0.5236;
dm_max = 0.5236;
dn_max = 0.5236;


%% Gains

% Rate loop gains
Kp_p = 1; Kd_p = 1;     % roll rate gains
Kp_q = 5; Kd_q = 1;     % pitch rate gains
Kp_r = 1; Kd_r = 1;     % yaw rate gains


% Deflection loop gains
Kp_l = 0.35;
Kp_m = 0.5;
Kp_n = 1;
Kp_u = 0.2;

%% Relevant outputs

phi = x0(10);
theta = x0(11);
psi = x0(12);

p = x0(7);
q = x0(8);
r = x0(9);

u = x0(4);

%% Angle references
phi_ref = p_ref(1);     % desired roll
theta_ref = p_ref(2);   % desired pitch
psi_ref = p_ref(3);     % desired yaw

u_ref = p_ref(4);       % desired throttle

%% Calculating rate setpoints
% Errors in our ways (orientation errors)
e_phi = (phi_ref - phi);
e_theta = (theta_ref - theta);
e_psi = (psi_ref - psi);
e_u = (u_ref - u);

p_desired = max(-p_max, min(p_max, Kp_p * e_phi));
q_desired = max(-q_max, min(q_max, Kp_q * e_theta));
r_desired = max(-r_max, min(r_max, Kp_r * e_psi));

rate_debug = [p_desired; q_desired; r_desired];

%% Calculating control surface deflections
% Errors in our ways (rate errors)
e_p = (p_desired - p);
e_q = -(q_desired - q);
e_r = -(r_desired - r);

dl_cmd = max(-dl_max, min(dl_max, Kp_l * e_p));
dm_cmd = max(-dm_max, min(dm_max, Kp_m * e_q));
dn_cmd = max(-dn_max, min(dn_max, Kp_n * e_r));
dT_cmd = max(0, min(1, Kp_u * e_u + dT_trim));

u_cmd = [dl_cmd; dm_cmd; dn_cmd; dT_cmd];
end

