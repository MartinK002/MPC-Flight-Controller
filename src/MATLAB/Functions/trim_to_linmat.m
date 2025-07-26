function [A_long, B_long, A_lat_c, B_lat_c] = trim_to_linmat(x_trim)
%model_linearize(x_trim) A function that linearizes the RC_MODEL.m
%equations of motion with respect to current state x_trim
%   Input: current sampled state
%   Output: Longitudinal and lateral system and control matrices

%% Extracting necessary states for linearization

u_0 = x_trim(4);
theta_0 = x_trim(11);

%% Processing extracted states into intermediate variables

one_over_u_zero = 1/(u_0 - Z_alfadot_0);

%% Necessary aero coefficients

%% Calculating matrix parameters - long


% nonzero components in A_long_c
A_u_u = X_u_0 - T_0*cos(alfa_T)/(m*u_0); A_alfa_u = X_alfa_0; A_theta_u = -g * cos(theta_0);

A_u_alfa = (Z_u_0 - T_0*sin(alfa_T)/(m*u_0)) / one_over_u_zero; A_alfa_alfa = Z_alfa_0 / one_over_u_zero; 
A_q_alfa = (u_0 + Z_q_0) / one_over_u_zero; A_theta_alfa = -g*sin(theta_0) / one_over_u_zero;

A_u_q = M_alfadot_0 * (Z_u_0 - T_0*sin(alfa_T)/(m*u_0)) / one_over_u_zero;
A_alfa_q = M_alfa_0 + (M_alfadot_0 * Z_alfa_0) / one_over_u_zero;
A_q_q = M_q_0 + M_alfadot_0 * (u_0 + Z_q_0) / one_over_u_zero;
A_theta_q = -M_alfadot_0 * g * sin(theta_0) / one_over_u_zero;

A_long_c = [A_u_u A_alfa_u 0 A_theta_u; 
     A_u_alfa A_alfa_alfa A_q_alfa A_theta_alfa;
     A_u_q A_alfa_q A_q_q A_theta_q;
     0 0 1 0];

% nonzero components in B_long_c
B_deltam_alfa = Z_deltam_0 / one_over_u_zero;
B_deltam_q = M_deltam_0 + M_alfadot_0 * Z_deltam_0 / one_over_u_zero;

B_long_c = [0; B_deltam_alfa; B_deltam_q; 0]; % dodati delta_t

%% Calculating matrix parameters - lat

% nonzero components in A_lat_c
A_beta_beta = Y_beta_0 / u_0; 
A_p_beta = Y_p_0 / u_0; 
A_r_beta = Y_r_0 / u_0 - 1;
A_phi_beta = g * cos(theta_0) / u_0;

A_beta_p = L_beta_0;
A_p_p = L_p_0;
A_r_p = L_r_0;

A_beta_r = N_beta_0;
A_p_r = N_p_0;
A_r_r = N_r_0;

A_r_phi = tan(theta_0);

A_lat_c = [A_beta_beta A_p_beta A_r_beta A_phi_beta;
           A_beta_p A_p_p A_r_p 0;
           A_beta_r A_p_r A_r_r 0;
           0 1 A_r_phi 0];

% nonzero components in B_lat_c
B_deltan_beta = Y_deltan_0 / u_0;
B_deltan_p = L_deltan_0;
B_deltan_r = N_delan_0;

B_deltal_p = L_deltal_0;
B_deltal_r = N_deltal_0;

B_lat_c = [0 B_deltan_beta;
         B_deltal_p B_deltan_p;
         B_deltal_r B_deltan_r;
         0 0];


end

