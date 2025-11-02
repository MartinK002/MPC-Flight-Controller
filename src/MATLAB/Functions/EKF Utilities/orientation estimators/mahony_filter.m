function [q_new, b_omeganew] = mahony_filter(f, omega, mag, q_prev, b_omegaprev, dt)
%UNTITLED Summary of this function goes here
%   Estimates orientation quaternion from body to NED for use in EKF
persistent m_ref g_ref K_i K_p

if(isempty(m_ref) || isempty(g_ref))
    I = 62.5833 * pi/180; % mag inclination
    m_ref = [cos(I);0;sin(I)]; % true north magnetic reference
    m_ref = m_ref / norm(m_ref);

    g_ref = [0;0;-1];    % gravity field reference
end

if(isempty(K_i) || isempty(K_p))
    K_i = 0;
    K_p = 0.01;
end

%% Normalize inputs
a = f / norm(f);
mag = mag / norm(mag);

%% Change quaternion q from body -> NED to NED -> body
q_temp = [q_prev(1); q_prev(2:4)];

%% Estimate gravity and magnetic field vectors
g_hat = quat_rotate(q_temp, g_ref);
m_hat = quat_rotate(q_temp, m_ref);

%% Calculate errors
err_a = cross(a, g_hat);
err_m = cross(mag, m_hat);

err_total = err_a + err_m;

%% Bias dynamics
bDot_omega = @(err) -K_i*err;
b_omega = b_omegaprev + bDot_omega(err_total)*dt;

%% Correction
omega_corr = omega - b_omega + K_p*err_total;

%% Skew symetric function handle
Omega = @(omx, omy, omz) [0 -omx -omy -omz; omx  0  omz -omy; omy -omz  0  omx; omz  omy -omx  0];

%% Quat dynamics
%qDot = 0.5 * Omega(omega_corr(1), omega_corr(2), omega_corr(3)) * q_temp;
qDot = (0.5 * quatmultiply(q_temp', [0;omega_corr]'))';

%% Generating new quaternion
q_tempnew = q_temp + qDot*dt;
q_tempnew = q_tempnew/norm(q_tempnew);

%% Change quat back to body -> NED
q_new = [q_tempnew(1); q_tempnew(2:4)];
b_omeganew = b_omega;

end

