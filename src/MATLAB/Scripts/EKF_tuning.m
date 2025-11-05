%% Unpacking data from core flight dynamics simulation

%save('EKF_data.mat', 'X_out', 'Xdot_out', 't_sim', 'i', 'simstep')
clear all
close all
load('EKF_data.mat')
x_pos = X_out(1,1:i); % x pozicija
y_pos = X_out(2,1:i); % y pozicija
z_pos = X_out(3,1:i); % z pozicija
u = X_out(4,1);    % x brzina (body)
v = X_out(5,1);     % y brzina (body)
w = X_out(6,1);   % z brzina (body)
% p = X_out(7,1:i);     % roll brzina
% q = X_out(8,1:i);    % pitch brzina
% r = X_out(9,1:i);     % yaw brzina
phi = X_out(10,1:i);   % roll
theta = X_out(11,1:i); % pitch
psi = wrapToPi(X_out(12,1:i));   % yaw (heading)
v_N = Xdot_out(1, 1:i);
v_E = Xdot_out(2, 1:i);
v_D = Xdot_out(3, 1:i);

lenSim = i;
%% Building EKF state vector

wind = zeros(2, length(t_sim));

R_NED2b = rotmat_NED_2_body(phi(1), theta(1), psi(1));
R_b2NED = R_NED2b';
p0 = [x_pos(1); y_pos(1); z_pos(1)];
v0 = R_b2NED * [u(1); v(1); w(1)];
quat0 = rotm2quat(R_b2NED)';
b_a0 = [-0.2987; -0.2871; 0.1841];
b_g0 = [-0.0002; 0.0244; 0.0035];
x_hat0 = [p0; v0; b_a0; b_g0;  quat0; wind(:, 1)];

%% Sampling frequencies of sensors
f_GPS = 1;
f_baro = 50;
f_pitot = 20;
f_mag = 100;

T_GPS = 1/f_GPS;
T_baro = 1/f_baro;
T_pitot = 1/f_pitot;
T_mag = 1/f_mag;

EKF_dt = 1/500;
t_ekf = t_sim(1):EKF_dt:t_sim(length(x_pos));

%% Setting up EKF matrices
varVec_pos = 1e-2*[0.11^2; 0.11^2; 1/20*0.11^2];
varVec_vel = 1e-1*[0.5^2; 0.5^2; 1/20*0.5^2];
varVec_ba = 10*[4.797e-07; 4.476e-07; 4.528e-07];
varVec_bg = 50*[7.264e-08; 8.729e-08; 1.258e-07];
varVec_quat = [1e-5; 1e-4; 1e-4; 1e-4];
varVec_wind = [0^2; 0^2];   % no wind in sim for now


Q = EKF_dt * diag([varVec_pos; varVec_vel; varVec_ba; varVec_bg; varVec_quat; varVec_wind]);

R_GPS = T_GPS*diag([2.9652^2 * ones(3,1); 0.0250^2 * ones(3,1)]);
R_baro = T_baro*diag([(23.9098)^2]);
R_pitot = T_pitot*diag([8.6184^2]);
% R_mag = T_mag*diag((sqrt([26.5180; 28.9879; 26.3760]) * 10^-6).^2);
R_mag = 0.25*T_mag * [0.0073 0.0025 0.0016;
    0.0025 0.0054 -0.0039;
    0.0016 -0.0039 0.0046];

P_prev = 1*eye(18);

%% Preallocating
sample_time_GPS = 0;
sample_time_baro = 0;
sample_time_pitot = 5e-3;
sample_time_mag = 0;
sample_time_IMU = 0;

% Allocate estimation vector
x_hat = zeros(18, length(t_ekf));
x_hat(:, 1) = x_hat0;
EKF_idx = 1;

% Allocate bias vector
b_a = [b_a0, zeros(3, length(t_sim))];
b_g = [b_g0, zeros(3, length(t_sim))];

%% Mahoney and Madgwick stuff
sample_time_MahMadg = 0;
T_mahMadg = 1/1000;
mahIdx = 1;

q_mahprev = quat0;
b_gmahprev = b_g0;
q_mah_out = zeros(4,1);
b_gmah_out = zeros(3,1);

%% Simulating EKF on simulation state vector dataset
for idx = 1:lenSim


    % Measure and innovate based on sensor readings
    if(sample_time_GPS >= T_GPS)
        sensorEnumerator = EKFSensorCall.GPS;
        z_GPS = GPS_model(X_out(:, idx), T_GPS);
        R = R_GPS;
        sample_time_GPS = 0;
        measurement = z_GPS;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, EKF_idx) = x_hatNew;
    end

    if (sample_time_baro >= T_baro)
        sensorEnumerator = EKFSensorCall.BAROMETER;
        z_baro = bmp390_model(X_out(:, idx), T_baro);
        R = R_baro;
        sample_time_baro = 0;
        measurement = z_baro;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, EKF_idx) = x_hatNew;
    end


    if (sample_time_pitot >= T_pitot)
        sensorEnumerator = EKFSensorCall.PITOT;
        z_pitot = pitot_model(X_out(:, idx), wind(:, idx), T_pitot);
        R = R_pitot;
        sample_time_pitot = 0;
        measurement = z_pitot;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, EKF_idx) = x_hatNew;
    end

    if (sample_time_mag >= T_mag)
        sensorEnumerator = EKFSensorCall.MAGNETOMETER;
        z_mag = mag_model(X_out(:, idx), T_mag);
        R = R_mag;
        sample_time_mag = 0;
        measurement = z_mag;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, EKF_idx) = x_hatNew;

    end

    % if (sample_time_MahMadg >= T_mahMadg)
    %     % Mahoney test
    %     sample_time_MahMadg = 0;
    %     z_mag = mag_model(X_out(:, idx), T_mahMadg);
    %     [f, omega_meas] = IMU_model(X_out(:, idx), Xdot_out(:, idx), b_a(:, idx), b_g(:, idx), T_mahMadg);
    %     [q_mah, b_gmah] = mahony_filter(f, omega_meas, z_mag, q_mahprev, b_gmahprev, T_mahMadg);
    %     q_mah_out(:,mahIdx) = q_mah;
    %     b_gmah_out(:,mahIdx) = b_gmah;
    %     t_mah(mahIdx) = t_ekf(EKF_idx);
    %     q_mahprev = q_mah;
    %     b_gmahprev = b_gmah;
    %     mahIdx = mahIdx + 1;
    % end

    % Propagate EKF
    if(sample_time_IMU >= EKF_dt)

        [f, omega_meas] = IMU_model(X_out(:, idx), Xdot_out(:, idx), b_a(:, idx), b_g(:, idx), EKF_dt);
        f_plot(:, EKF_idx) = omega_meas;
        IMUMeasurements = [f;omega_meas];
        [x_hatNew, P_new] = EKF_propagate(x_hat(:, EKF_idx), IMUMeasurements, P_prev, Q, EKF_dt);
        P_prev = P_new;
        EKF_idx = EKF_idx + 1;
        x_hat(:, EKF_idx) = x_hatNew;
        sample_time_IMU = 0;
        trace_P(EKF_idx) = trace(P_prev);
        if(trace_P(EKF_idx)>12e24)
            P_max = P_prev;
        end


    end

    % Simulate bias dynamics
    [b_aNew, b_gNew] = biasDynamics([b_a(:, idx); b_g(:, idx)], simstep); % simming according to flight model sim timestep
    b_a(:, idx+1) = b_aNew;
    b_g(:, idx+1) = b_gNew;

    % Increment counter
    sample_time_GPS = sample_time_GPS + simstep;
    sample_time_baro = sample_time_baro + simstep;
    sample_time_pitot = sample_time_pitot + simstep;
    sample_time_mag = sample_time_mag + simstep;
    sample_time_IMU = sample_time_IMU + simstep;
    sample_time_MahMadg = sample_time_MahMadg + simstep;

end
clear RC_guidance_workspace

% for idx = 1:size(q_mah_out, 2)
%     out = quat2eul(q_mah_out(:,idx)');
%     psi_mah(idx) = out(1);
%     theta_mah(idx) = out(2);
%     phi_mah(idx) = out(3);
% end

%% Orientation estimation
% figure(5)
% subplot(131)
% plot(t_mah, phi_mah, 'r'); hold on
% plot(t_sim(1:length(x_pos)), phi, '--k');
% legend('phi Mahoney', 'phi true')
% xlabel('t [s]')
% ylabel('phi [rad]')
% grid on
% 
% subplot(132)
% plot(t_mah, theta_mah, 'r'); hold on
% plot(t_sim(1:length(x_pos)), theta, '--k');
% legend('theta Mahoney', 'theta true')
% xlabel('t [s]')
% ylabel('theta [rad]')
% grid on
% 
% subplot(133)
% plot(t_mah, psi_mah, 'r'); hold on
% plot(t_sim(1:length(x_pos)), psi, '--k');
% legend('psi Mahoney', 'psi true')
% xlabel('t [s]')
% ylabel('psi [rad]')
% grid on

%% Unpacking
p_est = [x_hat(1:3, 1:length(t_ekf))];
v_est = [x_hat(4:6, 1:length(t_ekf))];
b_aest = [x_hat(7:9, 1:length(t_ekf))];
b_gest = [x_hat(10:12, 1:length(t_ekf))];
q_est = [x_hat(13:16, 1:length(t_ekf))];
w_est = [x_hat(17:18, 1:length(t_ekf))];

for idx = 1:size(q_est, 2)
    out = quat2eul(q_est(:,idx)');
    psi_est(idx) = out(1);
    theta_est(idx) = out(2);
    phi_est(idx) = out(3);
end

%% Plotting position
figure(1)
subplot(231)
plot(t_ekf, p_est(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), x_pos, '--k');
legend('p_N estimated', 'p_N true')
xlabel('t [s]')
ylabel('p_N [m]')
grid on

subplot(232)
plot(t_ekf, p_est(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), y_pos, '--k');
legend('p_E estimated', 'p_E true')
xlabel('t [s]')
ylabel('p_E [m]')
grid on

subplot(233)
plot(t_ekf, p_est(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), z_pos, '--k');
legend('p_D estimated', 'p_D true')
xlabel('t [s]')
ylabel('p_D [m]')
grid on

% Velocity
subplot(234)
plot(t_ekf, v_est(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), v_N, '--k');
legend('v_N estimated', 'v_N true')
xlabel('t [s]')
ylabel('v_N [m/s]')
grid on

subplot(235)
plot(t_ekf, v_est(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), v_E, '--k');
legend('v_E estimated', 'v_E true')
xlabel('t [s]')
ylabel('v_E [m]')
grid on

subplot(236)
plot(t_ekf, v_est(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), v_D, '--k');
legend('v_D estimated', 'v_D true')
xlabel('t [s]')
ylabel('v_D [m]')
grid on

%% Plotting orientation
figure(2)
subplot(131)
plot(t_ekf, phi_est, 'r'); hold on
plot(t_sim(1:length(x_pos)), phi, '--k');
legend('phi estimated', 'phi true')
xlabel('t [s]')
ylabel('phi [rad]')
grid on

subplot(132)
plot(t_ekf, theta_est, 'r'); hold on
plot(t_sim(1:length(x_pos)), theta, '--k');
legend('theta estimated', 'theta true')
xlabel('t [s]')
ylabel('theta [rad]')
grid on

subplot(133)
plot(t_ekf, psi_est, 'r'); hold on
plot(t_sim(1:length(x_pos)), psi, '--k');
legend('psi estimated', 'psi true')
xlabel('t [s]')
ylabel('psi [rad]')
grid on

%% Plotting biases

% accel bias
figure(3)
subplot(231)
plot(t_ekf, b_aest(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_a(1, 1:lenSim), '--k');
legend('b_{ax}', 'b_{ax} true')
xlabel('t [s]')
ylabel('b_{ax}')
grid on

subplot(232)
plot(t_ekf, b_aest(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_a(2, 1:lenSim), '--k');
legend('b_{ay}', 'b_{ay} true')
xlabel('t [s]')
ylabel('b_{ay}')
grid on

subplot(233)
plot(t_ekf, b_aest(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_a(3, 1:lenSim), '--k');
legend('b_{az}', 'b_{az} true')
xlabel('t [s]')
ylabel('b_{az}')
grid on

% Gyro bias
subplot(234)
plot(t_ekf, b_gest(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_g(1, 1:lenSim), '--k');
legend('b_{gx}', 'b_{gx} true')
xlabel('t [s]')
ylabel('b_{gx}')
grid on

subplot(235)
plot(t_ekf, b_gest(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_g(2, 1:lenSim), '--k');
legend('b_{gy}', 'b_{gy} true')
xlabel('t [s]')
ylabel('b_{gy}')
grid on

subplot(236)
plot(t_ekf, b_gest(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_g(3, 1:lenSim), '--k');
legend('b_{gz}', 'b_{gz} true')
xlabel('t [s]')
ylabel('b_{gz}')
grid on

figure(4)
plot(t_ekf, trace_P(1:length(t_ekf)))
xlabel('t [s]')
ylabel('trace(P)')
grid on

% phi = deg2rad(12);
% theta = deg2rad(-5);
% psi = deg2rad(82);
%
% R_NED2b = rotmat_NED_2_body(phi, theta, psi);
% q = rotm2quat(R_NED2b')'
%
% rad2deg(quat2eul(q'))

