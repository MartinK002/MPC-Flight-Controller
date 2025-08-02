clc
clear all
close all
linewidth = 2;
d2r = pi/180;
global segmentSelect segment threshold terminate integral_z Td R
global theta_start
integral_z = 0;

terminate = false;
%% Sim and animation nonsense
simstep = 1e-3; % simulation step [s]
animstep = 100; % animation step

Tspan = 20; % simulation time end
Td = 1/50;  % discretization time
T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED

segmentSelect = 1;             % initializing segmentSelect
threshold = 5;                % initializing segment endpoint detection threshold [m]

%% Defining waypoints in NWU
R = 20;
% Waypoints in NWU
p0 = [10; 0; 10];
p1 = [80; 0; 15];
p2 = [60; 80; 10];

waypointsNWU = [p0 p1 p2];
waypoint_speed = [10 10];   % desired speed on each segment

% transforming NWU waypoints to NED for use in PP guidance
for i = 1:size(waypointsNWU, 2)
    waypoints(:, i) = T_NWU2NED * waypointsNWU(:, i);
end

% creating segment struct with points and extra parameters
for i=1:size(waypoints, 2) - 1
    segment(i).mode = 'line';
    segment(i).startPoint = waypoints(1:2, i);
    segment(i).startAlt = waypoints(3, i);
    segment(i).endPoint = waypoints(1:2, i+1);
    segment(i).endAlt = waypoints(3, i+1);

    if isequal(segment(i).mode, 'line')
        segment(i).special.centerPoint = [0; 0];
    end

    segment(i).special.turnDir = 0;
    segment(i).special.speed = waypoint_speed(i);
    segment(i).special.radius = inf;
end

segment = process_segments(segment);

for(i = 1:length(segment))
    plot3(segment(i).startPoint(1), segment(i).startPoint(2), segment(i).startAlt, 'ro');
    hold on
    plot3(segment(i).endPoint(1), segment(i).endPoint(2), segment(i).endAlt, 'ro');

end
for i=1:size(waypoints,2)
    plot3(waypoints(1,i), waypoints(2,i), waypoints(3,i), 'bo')
end
axis equal
grid on

% initial control (trim)
delta_l = 0;
delta_m = -0.0945;
delta_n = 0;
delta_T = 0.3388;

x0 = [0 0 -10 9.1019 0 1.1921 0 0 0 0 0.1302 0 delta_l delta_m delta_n delta_T]'; % initial conditions (trim)
u0 = [delta_l delta_m delta_n delta_T]'; % initial control input

n = length(x0);
m = length(u0);

theta_start = x0(11);

u = u0;
x = x0;
x_sampled = x0;
sample_timer = 0;
%% Simming with RK4
dt = simstep;
t_sim = zeros(Tspan/simstep + 1, 1);    % initializing sim time vector
t_current = 0;                          % initial time
X_out = zeros(n, length(t_sim));       % init output state vector for all steps
U_out = zeros(m, length(t_sim));        % init control state vector for all steps
P_goal_out = zeros(3, length(t_sim));   % same thing but for p_goal
p_goal = zeros(3,1);
p_ref = zeros(4,1);
P_ref_out = zeros(4, length(t_sim));

rate_setpoints = zeros(3,1);
rate_setpoint_out = zeros(3, length(t_sim));
% Going from t0 to Tspan
for i = 1:length(t_sim)+1

    t_sim(i) = t_current;   % storing sim time for plotting
    sample_timer = sample_timer + simstep;  % storing time to determine when to sample

    % if its time to sample, refresh get new updated reference and use it
    % to generate MPC control
    if sample_timer >= Td
        [p_ref, p_goal] = L1_TECS_guidance(x_sampled(1:3), x_sampled(4:6));   % reference + goal point for debugging
        % u = MPC_Controller_w_actuator_dyn(x_sampled, u, p_ref, Td);    % calculating MPC control
        [u, rate_setpoints] = IPD_Controller(out(1), out(2), out(3), x_sampled);
        sample_timer = 0;   % resetting sample timer
    end

    % Integrating with RK4
    k1 = RC_MODEL(u, x);
    k2 = RC_MODEL(u, x + 0.5*dt*k1);
    k3 = RC_MODEL(u, x + 0.5*dt*k2);
    k4 = RC_MODEL(u, x + dt*k3);
    x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    x_sampled = x;  % recording sample in case its time to do generate control

    X_out(:,i) = x; % storing states for plotting
    U_out(:,i) = u; % storing outputs for plotting
    P_goal_out(:, i) = p_goal;  % storing p_goal for plotting
    P_ref_out(:,i) = p_ref;
    rate_setpoint_out(:, i) = rate_setpoints;

    t_current = t_current + simstep;    % updating current sim time
    fprintf("Current sim time: %f \n", t_current);  % displaying sim time

    if terminate        % check if its time to end sim or if fault has appeared (NaN in jacobian, MPC or PP)
        break
    end
end

