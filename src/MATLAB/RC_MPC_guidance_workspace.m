clc
clear
linewidth = 2;
d2r = pi/180;

%% Sim and animation nonsense
simstep = 1e-3;
animstep = 100;
terminate_flag = false;

Tspan = 50;
Td = 1/50;
T_NED2NWU = diag([1 -1 -1]);
T_NWU2NED = T_NED2NWU';

global segment_select waypoints waypoint_speed threshold
segment_select = 1;
threshold = 1^2;

%% Defining waypoints in NWU
p0 = [ ];
p1 = [ ];
p3 = [ ];

waypoints = [p0 p1 p2];
waypoint_speed = [10 10];

% transforming NWU waypoints to NED
for i = 1:size(waypoints, 2)
    waypoints(:, i) = T_NWU2NED * waypoints(:, i);
end

x0 = [0 0 0 9.1019 0 1.1921 0 0 0 0 0.1302 0]'; % initial conditions
u0 = [0 -0.0945 0 0.3388]'; % initial control input

%% Running the sim, extracting the results
res = sim('D:\Matlab\MPC-Flight-Controller\models\RC_SIM_MODEL.slx');

x = res.x.signals.values;

x_pos = x(:, 1)'; % x pozicija
y_pos = x(:, 2)'; % y pozicija
z_pos = x(:, 3)'; % z pozicija
u = x(:, 4)';    % x brzina (body)
v = x(:, 5)';     % y brzina (body)
w = x(:, 6)';    % z brzina (body)
p = x(:, 7)';     % roll brzina
q = x(:, 8)';     % pitch brzina
r = x(:, 9)';     % yaw brzina
phi = x(:, 10)';   % roll
theta = x(:, 11)'; % pitch
psi = x(:, 12)';   % yaw (heading)
Va = sqrt(u.^2 + v.^2 + w.^2);

alfa = atan2(w,u)*d2r^-1;
beta = asin(v./Va)*d2r^-1;
Tsim = res.tout;
U = res.U.signals.values;

v_x = gradient(x_pos,Tsim);
v_y = gradient(y_pos,Tsim);
v_z = gradient(z_pos,Tsim);
