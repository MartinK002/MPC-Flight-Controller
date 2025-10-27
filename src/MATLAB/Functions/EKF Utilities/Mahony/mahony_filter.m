function q_new = mahony_filter(f, omega, mag, q_prev, b_omegaprev, dt)
%UNTITLED Summary of this function goes here
%   Detailed explanation goes here
persistent m_ref g_ref K_i K_p

if(isempty(m_ref) || isempty(g_ref))
    I = 62.5833 * pi/180; % mag inclination
    m_ref = 55e-6 * [cos(I);0;sin(I)]; % true north magnetic reference
    m_ref = m_ref / norm(m_ref);

    g_ref = [0;0;1];    % gravity field reference
end

if(isempty(K_i) || isempty(K_p))
    K_i = 0.05;
    K_p = 0.5;
end

%% Normalize inputs
a = f / norm(f);
mag = f/ norm(mag);


%% Estimate gravity and magnetic field vectors
g_hat = quat_rotate(q_prev, g_ref);
m_hat = quat_rotate(q_prev, m_ref);

%% Calculate errors
err_a = cross(a, g_hat);
err_m = cross(mag, m_hat);

err_total = err_a + err_m;

%% Bias dynamics
bDot_omega = (@err) -K_i*err;
b_omega = b_omegaprev + bDot_omega(err_total)*dt;

%% Correction
omega_corr = omega - b_omega + K_p*err_total;

%% Skew symetric function handle
Omega = @(omx, omy, omz) [0 -omx -omy -omz; omx  0  omz -omy; omy -omz  0  omx; omz  omy -omx  0];

%% Quat dynamics
qDot = 0.5 * Omega(omega_corr(1), omega_corr(2), omega_corr(3)) * q_prev;

%% Generating new quaternion
q_new = q_prev + qDot*dt;



end

