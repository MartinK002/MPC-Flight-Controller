%% Setting up EKF
R_NED2b = rotmat_NED_2_body(x0(10), x0(11), x0(12));
R_b2NED = R_NED2b';
p0 = [x0(1); x0(2); x0(3)];
v0 = R_b2NED * [x0(4); x0(5); x0(6)];
quat0 = rotm2quat(R_b2NED)';
b_a0 = [-0.2987; -0.2871; 0.1841];
b_g0 = [-0.0002; 0.0244; 0.0035];
x_hat0 = [p0; v0; b_a0; b_g0;  quat0; wind(:, 1)];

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
varVec_vel = [0.2379; 0.2219; 0.2240]; % δv process noise = var(accelerometer)
varVec_ba = [6.9260e-04; 6.6903e-04; 6.7290e-04].^2; % δb_a process noise = var(b_a)
varVec_bg = [2.6952e-04; 2.9545e-04; 3.5468e-04].^2; % δb_g process noise = var(b_g)
varVec_quat = [0.0299; 0.0354; 0.0545]; % δθ process noise = var(gyroscope)
varVec_wind = [0^2; 0^2];   % no wind in sim for now
Qc_struct = {varVec_pos; varVec_vel; varVec_ba; varVec_bg; varVec_quat; varVec_wind};

R_GPS = diag([2.9652^2 * ones(3,1); 0.0250^2 * ones(3,1)]);
R_baro = diag(23.9098^2);
R_pitot = 50*diag([8.6184^2]);
% R_mag = [0.0073 0.0025 0.0016;
%     0.0025 0.0054 -0.0039;
%     0.0016 -0.0039 0.0046];
R_mag = diag([0.0073, 0.0054, 0.0046]);

R_struct = {R_GPS, R_baro, R_pitot, R_mag};

