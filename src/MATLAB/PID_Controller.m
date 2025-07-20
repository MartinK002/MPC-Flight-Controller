function u_cmd = PID_Controller(x0, p_ref)
%PID_CONTROLLER Summary of this function goes here
%   Detailed explanation goes here

%% Misc crap
dT_trim = 0.3388;
dl_max = 0.5236;
dm_max = 0.5236;
dn_max = 0.5236;

%% Gains
Kp_phi = 1;
Kp_theta = 1.25;
Kp_psi = 0.1;
Kp_u = 0.1;

%% Relevant outputs

phi = x0(10);
theta = x0(11);
psi = x0(12);
u = x0(4);

%% References
phi_ref = p_ref(1);     % desired roll
theta_ref = p_ref(2);   % desired pitch
psi_ref = p_ref(3);     % desired yaw
u_ref = p_ref(4);       % desired throttle

%% Errors in our ways
e_phi = (phi_ref - phi);
e_theta = -(theta_ref - theta);
e_psi = -(psi_ref - psi);
e_u = (u_ref - u);

%% Controls
dl_cmd = max(-dl_max, min(dl_max, Kp_phi * e_phi));
dm_cmd = max(-dm_max, min(dm_max, Kp_theta * e_theta));
dn_cmd = max(-dn_max, min(dn_max, Kp_psi * e_psi));
dT_cmd = max(0, min(1, Kp_u * e_u + dT_trim));

u_cmd = [dl_cmd; dm_cmd; dn_cmd; dT_cmd];
end

