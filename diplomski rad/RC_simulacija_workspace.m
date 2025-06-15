clc
clear

linewidth = 2;
d2r = pi/180;
% x_pos = x(1);
% y_pos = x(2);
% z_pos = x(3);
% u = x(4);
% v = x(5);
% w = x(6);
% p = x(7);
% q = x(8);
% r = x(9);
% phi = x(10);
% theta = x(11);
% psi = x(12);
x_pos0 = 0; % x pozicija
y_pos0 = 0; % y pozicija
z_pos0 = 0; % z pozicija
u0 = 12;     % x brzina (body)
v0 = 0;     % y brzina (body)
w0 = 0;     % z brzina (body)
p0 = 0;     % roll brzina
q0 = 0;     % pitch brzina
r0 = 0;     % yaw brzina
phi0 = 0;   % roll
theta0 = 0*d2r; % pitch
psi0 = 0;   % yaw (heading)

delta_m = -6*d2r;
delta_l = 0*d2r;
delta_n = 0;
delta_T = 0.5;

x0 = [x_pos0 y_pos0 z_pos0 u0 v0 w0 p0 q0 r0 phi0 theta0 psi0]';
Tspan = 50;


res = sim('RC_SIM_MODEL.slx');

x = squeeze(res.x);

x_pos = x(1,:); % x pozicija
y_pos = x(2, :); % y pozicija
z_pos = x(3, :); % z pozicija
u = x(4, :);     % x brzina (body)
v = x(5, :);     % y brzina (body)
w = x(6, :);     % z brzina (body)
p = x(7, :);     % roll brzina
q = x(8, :);     % pitch brzina
r = x(9, :);     % yaw brzina
phi = x(10, :)*d2r^-1;   % roll
theta = x(11, :)*d2r^-1; % pitch
psi = x(12, :)*d2r^-1;   % yaw (heading)

Tsim = res.t;
U = res.U;

%% PLOT POZICIJE
figure(1)
subplot(131)
plot(Tsim, x_pos, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('x [m]');

subplot(132)
plot(Tsim, y_pos, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('y [m]');

subplot(133)
plot(Tsim, z_pos, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('z [m]');

%% PLOT BRZINA
figure(2)
subplot(131)
plot(Tsim, u, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('u [m/s]');

subplot(132)
plot(Tsim, v, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('v [m/s]');

subplot(133)
plot(Tsim, w, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('w [m/s]');

%% PLOT KUTNIH BRZINA
figure(3)
subplot(131)
plot(Tsim, p, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('p [rad/s]');

subplot(132)
plot(Tsim, q, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('q [rad/s]');

subplot(133)
plot(Tsim, r, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('r [rad/s]');

%% PLOT EULEROVIH KUTEVA
figure(4)
subplot(131)
plot(Tsim, phi, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('phi [deg]');

subplot(132)
plot(Tsim, theta, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('theta [deg]');

subplot(133)
plot(Tsim, psi, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('psi [deg]');