% %% Setting up EKF
% R_NED2b = rotmat_NED_2_body(x0(10), x0(11), x0(12));
% R_b2NED = R_NED2b';
% p0 = [x0(1); x0(2); x0(3)];
% v0 = R_b2NED * [x0(4); x0(5); x0(6)];
% quat0 = rotm2quat(R_b2NED)';
% b_a0 = [-0.2987; -0.2871; 0.1841];
% b_g0 = [-0.0002; 0.0244; 0.0035];
% x_hat0 = [p0; v0; b_a0; b_g0;  quat0; wind(:, 1)];

% Sample times
f_GPS = 5;
f_baro = 20;
f_pitot = 20;
f_mag = 100;

T_GPS = 1/f_GPS;
T_baro = 1/f_baro;
T_pitot = 1/f_pitot;
T_mag = 1/f_mag;
EKF_dt = 1/500;

deltaTime = {EKF_dt, T_GPS, T_baro, T_pitot, T_mag};

% EKF Matrices
P_prev = 0*eye(17);
%P_prev(7:12, 7:12) = eye(6);

varVec_pos = zeros(3,1);    % δp process noise
varVec_vel = [0.0048; 0.0044; 0.0045]; % δv process noise = var(accelerometer)
varVec_ba = [4.797e-07; 4.476e-07; 4.528e-07]; % δb_a process noise = var(b_a)
varVec_bg = [7.264e-08; 8.729e-08; 1.258e-07]; % δb_g process noise = var(b_g)
varVec_quat = [0.0006; 0.0007; 0.0011]*0.01; % δθ process noise = var(gyroscope)
varVec_wind = [0.1^2; 0.1^2];   % no wind in sim for now
Qc_struct = {varVec_pos; varVec_vel; varVec_ba; varVec_bg; varVec_quat; varVec_wind};

R_GPS = diag([2.9652^2 * ones(3,1); 0.0250^2 * ones(3,1)]);
R_baro = diag(11.4336);
R_pitot = diag([8.6184^2]);
R_mag = diag([1.4533e-04; 1.0886e-04; 9.2992e-05])*10;

R_struct = {R_GPS, R_baro, R_pitot, R_mag};

