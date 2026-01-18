%% Unpacking
%load("EKF_integration_debug_data.mat")
x_hat = X_hat_out;
t_ekf = t_sim(1:i);

x_pos = X_out(1,:); % x pozicija
y_pos = X_out(2,:); % y pozicija
z_pos = X_out(3,:); % z pozicija
u = X_out(4,1);    % x brzina (body)
v = X_out(5,1);     % y brzina (body)
w = X_out(6,1);   % z brzina (body)
% p = X_out(7,1:i);     % roll brzina
% q = X_out(8,1:i);    % pitch brzina
% r = X_out(9,1:i);     % yaw brzina
phi = X_out(10,:);   % roll
theta = X_out(11,:); % pitch
psi = wrapToPi(X_out(12,:));   % yaw (heading)
v_N = Xdot_out(1, :);
v_E = Xdot_out(2, :);
v_D = Xdot_out(3, :);

lenSim = i;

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
plot(t_ekf, rad2deg(phi_est), 'r'); hold on
plot(t_sim(1:length(x_pos)), rad2deg(phi), '--k');
legend('phi estimated', 'phi true')
xlabel('t [s]')
ylabel('phi [rad]')
grid on

subplot(132)
plot(t_ekf, rad2deg(theta_est), 'r'); hold on
plot(t_sim(1:length(x_pos)), rad2deg(theta), '--k');
legend('theta estimated', 'theta true')
xlabel('t [s]')
ylabel('theta [rad]')
grid on

subplot(133)
plot(t_ekf, rad2deg(psi_est), 'r'); hold on
plot(t_sim(1:length(x_pos)), rad2deg(psi), '--k');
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

%% Plotting wind
figure(4)
subplot(121)
plot(t_ekf, w_est(1, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), wind(1, 1:lenSim), '--k');
legend('w_{N}', 'w_{N} true')
xlabel('t [s]')
ylabel('w_{N}')
grid on

subplot(122)
plot(t_ekf, w_est(2, :), 'r'); hold on
plot(t_sim(1:length(x_pos)), wind(2, 1:lenSim), '--k');
legend('w_{E}', 'w_{E} true')
xlabel('t [s]')
ylabel('w_{E}')
grid on