% This script, when run after the guidance workspace script, draws the
% trajectory of the plane in the NWU coordinate system for visualization.

%% Extracting values
linewidth = 2;

T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED

x_pos = X_out(1,1:i); % x pozicija
y_pos = X_out(2,1:i); % y pozicija
z_pos = X_out(3,1:i); % z pozicija
u = X_out(4,1:i);    % x brzina (body)
% v = X_out(5,:);     % y brzina (body)
% w = X_out(6,:);   % z brzina (body)
p = X_out(7,1:i);     % roll brzina
q = X_out(8,1:i);    % pitch brzina
r = X_out(9,1:i);     % yaw brzina
phi = X_out(10,1:i);   % roll
theta = X_out(11,1:i); % pitch
psi = X_out(12,1:i);   % yaw (heading)
% Va = sqrt(u.^2 + v.^2 + w.^2);

% alfa = atan2(w,u)*d2r^-1;
% beta = asin(v./Va)*d2r^-1;
Tsim = t_sim(1:i);

% v_x = gradient(x_pos,Tsim);
% v_y = gradient(y_pos,Tsim);
% v_z = gradient(z_pos,Tsim);

% %% Getting animation values
% % Position
% x_anim = interp1(Tsim, x_pos, [0:1/animstep:Tspan]);
% y_anim = interp1(Tsim, y_pos, [0:1/animstep:Tspan]);
% z_anim = interp1(Tsim, z_pos, [0:1/animstep:Tspan]);
% 
% % Orientation
% phi_anim = interp1(Tsim, phi, [0:1/animstep:Tspan]);
% theta_anim = interp1(Tsim, theta, [0:1/animstep:Tspan]);
% psai_anim = interp1(Tsim, psi, [0:1/animstep:Tspan]);
graph_len = i;

%% Drawing the results

figure(1);
L = 2.5;

traj_cnt = 1;
r_NWUplot = zeros(3, length([1:animstep:length(Tsim)]));

r_NED =  [x_pos; y_pos; z_pos];

% filename = 'wp_tracking_ekf.gif';

for k=1:animstep:length(Tsim)-1
k = length(Tsim)-1;
    if k < length(Tsim) - 2
        cla;
    end
    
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

    R_NED2b = rotmat_NED_2_body(phi(k), theta(k), psi(k));
    R_b2NED = R_NED2b';

    bx = T_NED2NWU * (R_b2NED * [L; 0; 0]);
    by = T_NED2NWU * (R_b2NED * [0; L; 0]);
    bz = T_NED2NWU * (R_b2NED * [0; 0; L]);

    r_NWU = T_NED2NWU * r_NED(:,k);
    r_NWUplot(:, traj_cnt) = r_NWU;
    r_goal = T_NED2NWU * P_goal_out(:, k);

    
    % Drawing body axis triad
    quiver3(r_NWU(1), r_NWU(2), r_NWU(3), bx(1), bx(2), bx(3), 'r', 'LineWidth', 1.5);
    hold on
    quiver3(r_NWU(1), r_NWU(2), r_NWU(3), by(1), by(2), by(3), 'g', 'LineWidth', 1.5);
    quiver3(r_NWU(1), r_NWU(2), r_NWU(3), bz(1), bz(2), bz(3), 'b', 'LineWidth', 1.5);
    xlabel('North [m]'); ylabel('West [m]'); zlabel('Altitude [m]');

    % Drawing world axis triad (NWU) and trajectory
    quiver3(0, 0, 0, 1, 0, 0, 'k', 'LineWidth', 1.5);
    quiver3(0, 0, 0, 0, 1, 0, 'k', 'LineWidth', 1.5);
    quiver3(0, 0, 0, 0, 0, 1, 'k', 'LineWidth', 1.5);
    plot3(r_NWUplot(1, 1:traj_cnt), r_NWUplot(2, 1:traj_cnt), r_NWUplot(3, 1:traj_cnt), 'b:', 'LineWidth', linewidth);
    plot3(r_goal(1), r_goal(2), r_goal(3), 'ko', 'LineWidth', linewidth);
    axis equal
    grid on

    % Drawing waypoints
    for l=1:size(waypointsNWU, 2)
        plot3(waypointsNWU(1,l), waypointsNWU(2,l), waypointsNWU(3,l), 'ro', 'LineWidth', 3);
    end

    hold off

    pause(0.1);

    % Getting gif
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

    traj_cnt = traj_cnt + 1;


end

figure(2);
plot(Tsim, U_out(1, 1:graph_len), 'r', Tsim, U_out(2, 1:graph_len), 'g', Tsim, U_out(3, 1:graph_len), 'b', 'LineWidth', 2);
ylabel('Actuator demand');
hold on
plot(Tsim, U_out(4, 1:graph_len), 'k','LineWidth', 2);
hold off
xlabel('T [s]');
legend('dl (aileron)', 'dm (elevator)', 'dn (rudder)', 'dt (throttle)');
grid on

figure(3);
plot(Tsim, X_out(13, 1:graph_len), 'r', Tsim, X_out(14, 1:graph_len), 'g', Tsim, X_out(15, 1:graph_len), 'b', Tsim, X_out(16, 1:graph_len), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('Control surface deflection');
legend('dl (aileron)', 'dm (elevator)', 'dn (rudder)', 'dt (throttle)');
grid on


% PID Debugging
figure(4);
subplot(331)
plot(Tsim, X_out(4, 1:graph_len), 'r', Tsim, PID_debug_out(1, 1:graph_len), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('Velocity [m/s]');
legend('real', 'desired');
grid on

subplot(332)
plot(Tsim, X_out(3, 1:graph_len), 'r', Tsim, PID_debug_out(2, 1:graph_len), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('Z pos [m]');
legend('real', 'desired');
grid on


subplot(333)
plot(Tsim, rad2deg(X_out(11, 1:graph_len)), 'r', Tsim, rad2deg(PID_debug_out(3, 1:graph_len)), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('theta [°]');
legend('real', 'desired');
grid on

subplot(334)
plot(Tsim, rad2deg(X_out(10, 1:graph_len)), 'r', Tsim, rad2deg(PID_debug_out(4, 1:graph_len)), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('phi [°]');
legend('real', 'desired');
grid on

subplot(335)
plot(Tsim, rad2deg(X_out(7, 1:graph_len)), 'r', Tsim, rad2deg(PID_debug_out(5, 1:graph_len)), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('p [°/s]');
legend('real', 'desired');
grid on

subplot(336)
plot(Tsim, rad2deg(X_out(8, 1:graph_len)), 'r', Tsim, rad2deg(PID_debug_out(6, 1:graph_len)), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('q [°/s]');
legend('real', 'desired');
grid on

subplot(337)
plot(Tsim, rad2deg(X_out(9, 1:graph_len)), 'r', Tsim, rad2deg(PID_debug_out(7, 1:graph_len)), 'k', 'LineWidth', 2);
xlabel('T [s]');
ylabel('r [°/s]');
legend('real', 'desired');
grid on
