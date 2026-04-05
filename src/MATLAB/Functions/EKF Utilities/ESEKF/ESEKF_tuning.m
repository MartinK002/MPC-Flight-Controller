%% Unpacking data from core flight dynamics simulation

%save('EKF_data.mat', 'X_out', 'Xdot_out', 't_sim', 'i', 'simstep')
clear all
close all
load('EKF_data.mat')
fontSize = 15;
lineWidth = 1.5;
%t_sim = Tsim;
%i = length(t_sim);
%simstep = 1e-3;

seed = 8148;
rng(seed);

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

%% Setting up EKF matrices
EKF_Setup;
t_ekf = t_sim(1):EKF_dt:t_sim(length(x_pos));
%% Preallocating
sample_time_GPS = 0;
sample_time_baro = 0;
sample_time_pitot = 0;
sample_time_mag = 0;
sample_time_IMU = 0;

wrapper_timer = 0;

% Allocate estimation vector
x_hat = zeros(18, length(t_ekf));
x_hat(:, 1) = x_hat0;
EKF_idx = 1;
eigs_idx = 1;
eigs_total = zeros(length(x_hat0) - 1);

% Allocate bias vector
b_a = [b_a0];
b_g = [b_g0];

omega_filt = 0;
alpha = EKF_dt/(5e-3 + EKF_dt);

%% Simulating EKF on simulation state vector dataset
for idx = 1:lenSim


    % % Measure and innovate based on sensor readings
    % if(sample_time_GPS >= T_GPS)
    %     sensorEnumerator = EKFSensorCall.GPS;
    %     z_GPS = GPS_model(X_out(:, idx), T_GPS);
    %     R = R_GPS;
    %     sample_time_GPS = 0;
    %     measurement = z_GPS;
    %     [x_hatNew, P_new] = ESEKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
    %     P_prev = P_new;
    %     x_hat(:, EKF_idx) = x_hatNew;
    % end
    % 
    % if (sample_time_baro >= T_baro)
    %     sensorEnumerator = EKFSensorCall.BAROMETER;
    %     z_baro = bmp390_model(X_out(:, idx), T_baro);
    %     R = R_baro;
    %     sample_time_baro = 0;
    %     measurement = z_baro;
    %     [x_hatNew, P_new] = ESEKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
    %     P_prev = P_new;
    %     x_hat(:, EKF_idx) = x_hatNew;
    % end
    % 
    % 
    % if (sample_time_pitot >= T_pitot)
    %     sensorEnumerator = EKFSensorCall.PITOT;
    %     z_pitot = pitot_model(X_out(:, idx), wind(:, idx), T_pitot);
    %     R = R_pitot;
    %     sample_time_pitot = 0;
    %     measurement = z_pitot;
    %     [x_hatNew, P_new] = ESEKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
    %     P_prev = P_new;
    %     x_hat(:, EKF_idx) = x_hatNew;
    % end
    % 
    % if (sample_time_mag >= T_mag)
    %     sensorEnumerator = EKFSensorCall.MAGNETOMETER;
    %     z_mag = mag_model(X_out(:, idx), T_mag);
    %     R = R_mag;
    %     sample_time_mag = 0;
    %     measurement = z_mag;
    %     [x_hatNew, P_new] = ESEKF_innovate(x_hat(:,EKF_idx), measurement, P_prev, R, sensorEnumerator);
    %     P_prev = P_new;
    %     x_hat(:, EKF_idx) = x_hatNew;
    % 
    % end
    % 
    % % Propagate EKF
    % if(sample_time_IMU >= EKF_dt)
    % 
    %     [f, omega_meas] = IMU_model(X_out(:, idx), Xdot_out(:, idx), b_a(:, idx), b_g(:, idx), EKF_dt);
    %     omega_filt = omega_filt + alpha*(omega_meas-omega_filt);
    %     % omega_plot(:, EKF_idx) = omega_filt;
    %     % f_plot(:, EKF_idx) = omega_meas;
    %     IMUMeasurements = [f;omega_meas];
    %     [x_hatNew, P_new] = ESEKF_propagate(x_hat(:, EKF_idx), IMUMeasurements, P_prev, Q, EKF_dt);
    %     P_prev = P_new;
    %     EKF_idx = EKF_idx + 1;
    %     x_hat(:, EKF_idx) = x_hatNew;
    %     sample_time_IMU = 0;
    %     trace_P(EKF_idx) = trace(P_prev);
    %     if(trace_P(EKF_idx)>12e24)
    %         P_max = P_prev;
    %     end
    % 
    % 
    % end
    if(wrapper_timer >= EKF_dt)
        %[x_hatNew, P_new, omega_unused, eigs] = ESEKF_wrapper(x_hat(:, EKF_idx), X_out(:, idx), Xdot_out(:,idx), wind(:, idx), P_prev, Qc_struct, R_struct, deltaTime, b_a(:, idx), b_g(:, idx));
        [x_hatNew, P_new] = ESEKF_wrapper_aug(x_hat(:, EKF_idx), X_out(:, idx), Xdot_out(:,idx), wind(:, idx), P_prev, Qc_struct, R_struct, deltaTime, b_a(:, idx), b_g(:, idx));
        P_prev = P_new;
        EKF_idx = EKF_idx + 1;
        x_hat(:, EKF_idx) = x_hatNew;
        trace_P(EKF_idx) = trace(P_prev);
        wrapper_timer = 0;
        %eigs_total(:, end+1) = eigs;

    end

    % Simulate bias dynamics
    [b_aNew, b_gNew] = biasDynamics([b_a(:, idx); b_g(:, idx)], simstep); % simming according to flight model sim timestep
    b_a(:, idx+1) = b_aNew;
    b_g(:, idx+1) = b_gNew;

    % Increment counter
    wrapper_timer = wrapper_timer + simstep;
    % sample_time_GPS = sample_time_GPS + simstep;
    % sample_time_baro = sample_time_baro + simstep;
    % sample_time_pitot = sample_time_pitot + simstep;
    % sample_time_mag = sample_time_mag + simstep;
    % sample_time_IMU = sample_time_IMU + simstep;

end

clear RC_guidance_workspace
% plot(T_pitot*(1:size(eigs_total, 2)), eigs_total(1:6, :));
% legend('pn', 'pe', 'pd', 'vn', 've', 'vd', 'bax', 'bay', 'baz', 'bgx', 'bgy', 'bgz', 'q1', 'q2', 'q3', 'wn', 'we')
% xlabel('t [s]')
% ylabel('\lambda')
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
legend('p_N estimated', 'p_N true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('p_N [m]','FontSize', fontSize)
grid on

subplot(232)
plot(t_ekf, p_est(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), y_pos, '--k');
legend('p_E estimated', 'p_E true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('p_E [m]','FontSize', fontSize)
grid on

subplot(233)
plot(t_ekf, p_est(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), z_pos, '--k');
legend('p_D estimated', 'p_D true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('p_D [m]','FontSize', fontSize)
grid on

% Velocity
subplot(234)
plot(t_ekf, v_est(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), v_N, '--k');
legend('v_N estimated', 'v_N true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('v_N [m/s]','FontSize', fontSize)
grid on

subplot(235)
plot(t_ekf, v_est(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), v_E, '--k');
legend('v_E estimated', 'v_E true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('v_E [m]','FontSize', fontSize)
grid on

subplot(236)
plot(t_ekf, v_est(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), v_D, '--k');
legend('v_D estimated', 'v_D true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('v_D [m]','FontSize', fontSize)
grid on

%% Plotting orientation
figure(2)
subplot(131)
plot(t_ekf, rad2deg(phi_est), 'r'); hold on
plot(t_sim(1:length(x_pos)), rad2deg(phi), '--k');
legend('\phi estimated', '\phi true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('\phi [°]','FontSize', fontSize)
grid on

subplot(132)
plot(t_ekf, rad2deg(theta_est), 'r'); hold on
plot(t_sim(1:length(x_pos)), rad2deg(theta), '--k');
legend('\theta estimated', '\theta true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('\theta [°]','FontSize', fontSize)
grid on

subplot(133)
plot(t_ekf, rad2deg(psi_est), 'r'); hold on
plot(t_sim(1:length(x_pos)), rad2deg(psi), '--k');
legend('\psi estimated', '\psi true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('\psi [°]','FontSize', fontSize)
grid on

%% Plotting biases

% accel bias
figure(3)
subplot(231)
plot(t_ekf, b_aest(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_a(1, 1:lenSim), '--k');
legend('b_{ax}', 'b_{ax} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('b_{ax} [m/s^2]','FontSize', fontSize)
grid on

subplot(232)
plot(t_ekf, b_aest(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_a(2, 1:lenSim), '--k');
legend('b_{ay}', 'b_{ay} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('b_{ay} [m/s^2]','FontSize', fontSize)
grid on

subplot(233)
plot(t_ekf, b_aest(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_a(3, 1:lenSim), '--k');
legend('b_{az}', 'b_{az} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('b_{az} [m/s^2]','FontSize', fontSize)
grid on

% Gyro bias
subplot(234)
plot(t_ekf, b_gest(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_g(1, 1:lenSim), '--k');
legend('b_{gx}', 'b_{gx} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('b_{gx} [rad/s]','FontSize', fontSize)
grid on

subplot(235)
plot(t_ekf, b_gest(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_g(2, 1:lenSim), '--k');
legend('b_{gy}', 'b_{gy} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('b_{gy} [rad/s]','FontSize', fontSize)
grid on

subplot(236)
plot(t_ekf, b_gest(3, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), b_g(3, 1:lenSim), '--k');
legend('b_{gz}', 'b_{gz} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('b_{gz} [rad/s]','FontSize', fontSize)
grid on

%% Plotting wind
figure(4)
subplot(121)
plot(t_ekf, w_est(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), wind(1, 1:lenSim), '--k');
legend('w_{N}', 'w_{N} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('w_{N} [m/s]','FontSize', fontSize)
grid on

subplot(122)
plot(t_ekf, w_est(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), wind(2, 1:lenSim), '--k');
legend('w_{E}', 'w_{E} true','FontSize', fontSize)
xlabel('t [s]','FontSize', fontSize)
ylabel('w_{E} [m/s','FontSize', fontSize)
grid on

% % Plotting position
% figure(1)
% subplot(231)
% plot(t_ekf, p_est(1, :) - x_pos(1:EKF_dt/simstep:lenSim), 'r')
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{p_N} [m]','FontSize', fontSize)
% grid on
% 
% subplot(232)
% plot(t_ekf, p_est(2, :) - y_pos(1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{p_E} [m]','FontSize', fontSize)
% grid on
% 
% subplot(233)
% plot(t_ekf, p_est(3, :) - z_pos(1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{p_D} [m]','FontSize', fontSize)
% grid on
% 
% % Velocity
% subplot(234)
% plot(t_ekf, v_est(1, :) - v_N(1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{v_N} [m/s]','FontSize', fontSize)
% grid on
% 
% subplot(235)
% plot(t_ekf, v_est(2, :) - v_E(1:EKF_dt/simstep:lenSim), 'r'); hold on
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{v_E} [m]','FontSize', fontSize)
% grid on
% 
% subplot(236)
% plot(t_ekf, v_est(3, :) - v_D(1:EKF_dt/simstep:lenSim), 'r'); hold on
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{v_D} [m]','FontSize', fontSize)
% grid on
% 
% %% Plotting orientation
% figure(2)
% subplot(131)
% plot(t_ekf, rad2deg(phi_est) - rad2deg(phi(1:EKF_dt/simstep:lenSim)), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{\phi} [°]','FontSize', fontSize)
% grid on
% 
% subplot(132)
% plot(t_ekf, rad2deg(theta_est) - rad2deg(theta(1:EKF_dt/simstep:lenSim)), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{\theta} [°]','FontSize', fontSize)
% grid on
% 
% subplot(133)
% plot(t_ekf, rad2deg(psi_est) - rad2deg(psi(1:EKF_dt/simstep:lenSim)), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{\psi} [°]','FontSize', fontSize)
% grid on
% 
% %% Plotting biases
% 
% % accel bias
% figure(3)
% subplot(231)
% plot(t_ekf, b_aest(1, :) - b_a(1, 1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{b_{ax}} [m/s^2]','FontSize', fontSize)
% grid on
% 
% subplot(232)
% plot(t_ekf, b_aest(2, :) - b_a(2, 1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{b_{ay}} [m/s^2]','FontSize', fontSize)
% grid on
% 
% subplot(233)
% plot(t_ekf, b_aest(3, :) - b_a(3, 1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{b_{az}} [m/s^2]','FontSize', fontSize)
% grid on
% 
% % Gyro bias
% subplot(234)
% plot(t_ekf, b_gest(1, :) - b_g(1, 1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{b_{gx}} [rad/s]','FontSize', fontSize)
% grid on
% 
% subplot(235)
% plot(t_ekf, b_gest(2, :) - b_a(2, 1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e{b_{gy}} [rad/s]','FontSize', fontSize)
% grid on
% 
% subplot(236)
% plot(t_ekf, b_gest(3, :) - b_a(3, 1:EKF_dt/simstep:lenSim), 'r');
% xlabel('t [s]','FontSize', fontSize)
% ylabel('e_{b_{gz}} [rad/s]','FontSize', fontSize)
% grid on
% 
% %% Plotting wind
% figure(4)
% subplot(121)
% plot(t_ekf, w_est(1, :), 'r'); hold on
% plot(t_sim(1:length(x_pos)), wind(1, 1:lenSim), '--k');
% legend('w_{N}', 'w_{N} true','FontSize', fontSize)
% xlabel('t [s]','FontSize', fontSize)
% ylabel('w_{N} [m/s]','FontSize', fontSize)
% grid on
% 
% subplot(122)
% plot(t_ekf, w_est(2, :), 'r'); hold on
% plot(t_sim(1:length(x_pos)), wind(2, 1:lenSim), '--k');
% legend('w_{E}', 'w_{E} true','FontSize', fontSize)
% xlabel('t [s]','FontSize', fontSize)
% ylabel('w_{E} [m/s','FontSize', fontSize)
% grid on
% 
% figure(5)
% plot(t_ekf, trace_P(1:length(t_ekf)))
% xlabel('t [s]','FontSize', fontSize)
% ylabel('trace(P)','FontSize', fontSize)
% grid on

x_hat0_test = x_hat(:, end-1);
x_hat_test = x_hat(:, end);
P_test = P_new;

[f, omega_meas] = IMU_model(X_out(:, end), Xdot_out(:, end), b_a(:, end), b_g(:, end), 1e-2);
IMUMeasurements_test = [f;omega_meas];