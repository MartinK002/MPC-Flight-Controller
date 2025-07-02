clc
clear
linewidth = 2;
d2r = pi/180;

trim = 1;
animstep = 100;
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
    
    delta_m = 0;
    delta_l = 0;
    delta_n = 0;
    delta_T = 0;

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
phi = x(10, :);   % roll
theta = x(11, :); % pitch
psi = x(12, :);   % yaw (heading)
Va = sqrt(u.^2 + v.^2 + w.^2);

alfa = atan2(w,u)*d2r^-1;
beta = asin(v./Va)*d2r^-1;
Tsim = res.t;
U = res.U;

v_x = gradient(x_pos,Tsim);
v_y = gradient(y_pos,Tsim);
v_z = gradient(z_pos,Tsim);


figure(8);
L = 0.5;

traj_cnt = 1;
r_NWUplot = zeros(3, length([1:animstep:length(Tsim)]));

r_NED =  [x_pos; y_pos; z_pos];

% filename = 'los_trim.gif';

for k=1:animstep:length(Tsim)

    Rot_phi = [1 0 0;
               0 cos(phi(k)) sin(phi(k));
               0 -sin(phi(k)) cos(phi(k))];
    
    Rot_theta = [cos(theta(k)) 0 -sin(theta(k));
                 0 1 0;
                 sin(theta(k)) 0 cos(theta(k))];
    
    Rot_psi = [ cos(psi(k)) sin(psi(k)) 0;
               -sin(psi(k)) cos(psi(k)) 0;
                    0       0     1];
    
    R_NED2b = Rot_phi*Rot_theta*Rot_psi;  % rotacija iz NED u body
    R_b2NED = R_NED2b';
    T_NED2NWU = diag([1 -1 -1]);

    bx = T_NED2NWU * (R_b2NED * [L; 0; 0]);
    by = T_NED2NWU * (R_b2NED * [0; L; 0]);
    bz = T_NED2NWU * (R_b2NED * [0; 0; L]);

    r_NWU = T_NED2NWU * r_NED(:,k);
    r_NWUplot(:, traj_cnt) = r_NWU; 

    quiver3(r_NWU(1), r_NWU(2), r_NWU(3), bx(1), bx(2), bx(3), 'r', 'LineWidth', 1.5);
    hold on
    quiver3(r_NWU(1), r_NWU(2), r_NWU(3), by(1), by(2), by(3), 'g', 'LineWidth', 1.5);
    quiver3(r_NWU(1), r_NWU(2), r_NWU(3), bz(1), bz(2), bz(3), 'b', 'LineWidth', 1.5);
    xlabel('North [m]'); ylabel('West [m]'); zlabel('Altitude [m]');

    quiver3(0, 0, 0, 1, 0, 0, 'k', 'LineWidth', 1.5);
    quiver3(0, 0, 0, 0, 1, 0, 'k', 'LineWidth', 1.5);
    quiver3(0, 0, 0, 0, 0, 1, 'k', 'LineWidth', 1.5);
    plot3(r_NWUplot(1, 1:traj_cnt), r_NWUplot(2, 1:traj_cnt), r_NWUplot(3, 1:traj_cnt), 'r:', 'LineWidth', linewidth);
    axis equal
    grid on
    hold off

    pause(0.1);

    % drawnow
    % frame = getframe(gcf);
    % im = frame2im(frame);
    % [imind, cm] = rgb2ind(im, 256);
    % 
    % if k == 1
    %     imwrite(imind, cm, filename, 'gif', 'Loopcount', inf, 'DelayTime', 0.05);
    % else
    %     imwrite(imind, cm, filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.05);
    % end

    if k < length(Tsim)
        cla;
        traj_cnt = traj_cnt + 1;
    end


end