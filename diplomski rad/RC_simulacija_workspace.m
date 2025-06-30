clc
clear
linewidth = 2;
d2r = pi/180;

trim = 0;

%% Params
m = 1.238; % masa aviona kg, MOŽE SE PROMIJENITI
S_ref =  0.3042; % referentna površina m^2
b = 156e-2; % raspon krila m

c_Aw = 0.1950; % duljina tetive krila m
rho = 1.225; % gustoća zraka kg m^-3
%r_T = 1e-2; % krak sile potiska od CoM PROVJERI
i_w = 0*d2r; i_h = 0*d2r; % postavni kutevi horizontalnog i glavnog krila PROVJERI!!!
h_mbar = 0.3333; % (l_m-l_Aw)/c_Aw % normalizirani položaj CoM
g = 9.81;


Tspan = 50;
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

if trim == 1
    x0 =  [0 0 0 9.0356 0 1.2314 0 0 0 0 0.1355 0]'; % trim stanja
    % trim upravljacke povrsine
    delta_m = -0.1151;
    delta_l = 0;
    delta_n = 0;
    delta_T = 0.3444;
else

    x_pos0 = 0; % x pozicija
    y_pos0 = 0; % y pozicija
    z_pos0 = 0; % z pozicija
    u0 = 12;     % x brzina (body)
    v0 = 0;     % y brzina (body)
    w0 = -0.41;     % z brzina (body)
    p0 = 0;     % roll brzina
    q0 = 0;     % pitch brzina
    r0 = 0;     % yaw brzina
    phi0 = 0;   % roll
    theta0 = 0*d2r; % pitch
    psi0 = 0;   % yaw (heading)
    x0 = [x_pos0 y_pos0 z_pos0 u0 v0 w0 p0 q0 r0 phi0 theta0 psi0]';
    
    delta_m = -0.1151;
    delta_l = 0;
    delta_n = 0;
    delta_T = 0.3444;

end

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
Va = sqrt(u.^2 + v.^2 + w.^2);

alfa = atan2(w,u)*d2r^-1;
beta = asin(v./Va)*d2r^-1;
Tsim = res.t;
U = res.U;

v_x = gradient(x_pos,Tsim);
v_y = gradient(y_pos,Tsim);
v_z = gradient(z_pos,Tsim);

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

figure(5)
subplot(121)
plot(Tsim, alfa, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('alfa [deg]');

subplot(122)
plot(Tsim, beta, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('beta [deg]');

figure(6)
subplot(131)
plot(Tsim, v_x, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('v_x [deg]');

subplot(132)
plot(Tsim, v_y, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('v_y [deg]');

subplot(133)
plot(Tsim, v_z, 'LineWidth', linewidth);
xlabel('t [s]');
ylabel('v_z [deg]');


%% test


q_star = 0.5.*q./(Va./c_Aw);
C_N = 5.36.*alfa*d2r + 0.592*0 + 4.38*0 + 0.39*1*delta_m + 0.0955 - 1.5734 * q_star;
Q = 0.5*rho*Va.^2;
Z = Q.* S_ref .* -C_N;

F_test = Z - 9.81*m;

figure(7)
plot(Tsim, alfa)

%-1.0157